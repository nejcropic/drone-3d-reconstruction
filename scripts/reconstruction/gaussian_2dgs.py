"""Train 2D Gaussian surfels on a prepared dataset and write depth maps, test renders and metrics.

Runs as a plain script in the CUDA environment that has gsplat (for example Nerfstudio's), so it must
not import the project. --backend cpu is a slow reference renderer for tests on tiny images.
"""

import argparse
import json
import math
import time
from pathlib import Path

import cv2
import numpy as np
import torch
import torch.nn.functional as F

SSIM_WEIGHT = 0.2
NORMAL_WEIGHT, NORMAL_START = 0.05, 7 / 30  # start as a fraction of all iterations, from the 2DGS paper
DISTORTION_WEIGHT, DISTORTION_START = 0.01, 3 / 30
SAVE_EVERY = 5000
SH0 = 0.28209479177387814


def load_dataset(folder, downscale=1):
    """Undistorted images, pinhole intrinsics, OpenCV world-to-camera poses and coloured sparse points."""
    data = json.loads((folder / "transforms.json").read_text(encoding="utf-8"))
    k = np.array([[data["fl_x"], 0, data["cx"]], [0, data["fl_y"], data["cy"]], [0, 0, 1.0]])
    # COLMAP and gsplat put pixel centres at +0.5, OpenCV at integers.
    opencv_k = k - np.array([[0, 0, 0.5], [0, 0, 0.5], [0, 0, 0]])
    distortion = np.array([data[key] for key in ("k1", "k2", "p1", "p2")])
    split = {name: s for s in ("train", "val", "test") for name in data["{}_filenames".format(s)]}
    views = []
    for frame in data["frames"]:
        image = cv2.imread(str(folder / frame["file_path"]))
        if image is None:
            raise ValueError("Unreadable image {}".format(frame["file_path"]))
        image = cv2.undistort(image, opencv_k, distortion)
        if downscale > 1:
            image = cv2.resize(image, None, fx=1 / downscale, fy=1 / downscale, interpolation=cv2.INTER_AREA)
        pose = np.linalg.inv(np.array(frame["transform_matrix"]) @ np.diag([1.0, -1, -1, 1]))
        views.append({"name": Path(frame["file_path"]).name, "split": split[frame["file_path"]],
                      "image": torch.from_numpy(image[:, :, ::-1].copy()), "pose": torch.tensor(pose, dtype=torch.float32)})
    k = np.diag([1 / downscale, 1 / downscale, 1]) @ k
    points, colors = read_points(folder / data["ply_file_path"])
    return views, torch.tensor(k, dtype=torch.float32), points, colors


def read_points(path):
    raw = path.read_bytes()
    header, body = raw.split(b"end_header\n", 1)
    lines = header.decode().splitlines()
    kinds = {"float": "<f4", "double": "<f8", "uchar": "u1", "uint8": "u1", "float32": "<f4"}
    dtype = np.dtype([(line.split()[2], kinds[line.split()[1]]) for line in lines if line.startswith("property")])
    count = int(next(line.split()[2] for line in lines if line.startswith("element vertex")))
    if "format binary_little_endian 1.0" not in lines:
        raise ValueError("Expected a binary PLY.")
    rows = np.frombuffer(body, dtype, count)
    return (torch.tensor(np.stack([rows[c] for c in "xyz"], 1).astype(np.float32)),
            torch.tensor(np.stack([rows[c] for c in ("red", "green", "blue")], 1).astype(np.float32) / 255))


def rotation(quats):
    w, x, y, z = F.normalize(quats, dim=-1).unbind(-1)
    return torch.stack((1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y),
                        2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x),
                        2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)), -1).reshape(-1, 3, 3)


def harmonics(directions):
    """Real spherical harmonics of degree 1 and 2 with the signs used by 3DGS viewers."""
    x, y, z = F.normalize(directions, dim=-1).unbind(-1)
    a, b, c = 0.4886025119029199, 1.0925484305920792, 0.31539156525252005
    return torch.stack((-a * y, a * z, -a * x, b * x * y, -b * y * z, c * (3 * z * z - 1), -b * x * z,
                        b / 2 * (x * x - y * y)), -1)


def shade(params, pose):
    center = -pose[:3, :3].T @ pose[:3, 3]
    basis = harmonics((params["means"] - center).detach())
    return (0.5 + SH0 * params["sh0"] + torch.einsum("nk,nkc->nc", basis, params["shN"])).clamp_min(0)


def cpu_rasterize(means, quats, scales, opacities, colors, pose, k, width, height, tile=16):
    """Exact ray and disk intersection, sorted by centre depth. Same outputs as render()."""
    offset = torch.zeros(1, len(means), 2, requires_grad=True)  # screen shift; its gradient drives densification
    center = means @ pose[:3, :3].T + pose[:3, 3]
    axes = pose[:3, :3] @ rotation(quats)
    z = center[:, 2]
    with torch.no_grad():
        pixel = torch.stack((k[0, 0] * center[:, 0] / z + k[0, 2], k[1, 1] * center[:, 1] / z + k[1, 2]), 1)
        radius = 3 * scales.max(dim=1).values * k[0, 0] / z.clamp_min(1e-3) + 1
        visible = (z > 0.01) & (pixel[:, 0] + radius > 0) & (pixel[:, 0] - radius < width) \
            & (pixel[:, 1] + radius > 0) & (pixel[:, 1] - radius < height)
        order = torch.nonzero(visible)[:, 0]
        order = order[z[order].argsort()]
    rows = []
    for top in range(0, height, tile):
        row = []
        for left in range(0, width, tile):
            h, w = min(tile, height - top), min(tile, width - left)
            p, r = pixel[order], radius[order]
            ids = order[(p[:, 0] + r > left) & (p[:, 0] - r < left + w) & (p[:, 1] + r > top) & (p[:, 1] - r < top + h)]
            y, x = torch.meshgrid(torch.arange(h) + top + 0.5, torch.arange(w) + left + 0.5, indexing="ij")
            dx = (x.reshape(-1, 1) - k[0, 2] - offset[0, ids, 0]) / k[0, 0]
            dy = (y.reshape(-1, 1) - k[1, 2] - offset[0, ids, 1]) / k[1, 1]
            c, a = center[ids], axes[ids]
            slope = dx * a[:, 0, 2] + dy * a[:, 1, 2] + a[:, 2, 2]
            depth = (c * a[:, :, 2]).sum(1) / torch.where(slope.abs() < 1e-4, torch.full_like(slope, 1e-4), slope)
            delta = [depth * dx - c[:, 0], depth * dy - c[:, 1], depth - c[:, 2]]
            u = sum(delta[i] * a[:, i, 0] for i in range(3)) / scales[ids, 0]
            v = sum(delta[i] * a[:, i, 1] for i in range(3)) / scales[ids, 1]
            square = u * u + v * v
            alpha = opacities[ids] * torch.exp(-0.5 * square) * ((square < 9) & (depth > 0.01))
            through = torch.cumprod(torch.cat((torch.ones(h * w, 1), 1 - alpha), 1), 1)
            weight = alpha * through[:, :-1]
            total = weight.sum(1, keepdim=True)
            if len(ids):
                middle = (through[:, 1:] > 0.5).sum(1).clamp_max(len(ids) - 1)
                median = depth.gather(1, middle[:, None]) * (through[:, -1:] <= 0.5)
            else:
                median = torch.zeros(h * w, 1)
            expected = (weight * depth).sum(1, keepdim=True) / total.clamp_min(1e-10)
            facing = a[:, :, 2] * -torch.sign((c * a[:, :, 2]).sum(1, keepdim=True))
            spread = (weight * (depth - expected.detach()).abs()).sum(1, keepdim=True)
            row.append(torch.cat((weight @ colors[ids], expected, total, weight @ facing, spread, median), 1)
                       .reshape(h, w, 10))
        rows.append(torch.cat(row, 1))
    image = torch.cat(rows, 0)
    info = {"width": width, "height": height, "n_cameras": 1, "gaussian_ids": None, "gradient_2dgs": offset,
            "radii": (radius * visible).reshape(1, -1, 1).expand(-1, -1, 2)}
    normals = image[..., 5:8] @ pose[:3, :3]
    return image[..., :3], image[..., 3], image[..., 4], normals, image[..., 8], image[..., 9], info


def render(params, pose, k, width, height, backend):
    """Color, expected depth, alpha, world normals, distortion and median depth as H x W arrays."""
    scales, opacities = torch.exp(params["scales"]), torch.sigmoid(params["opacities"])
    colors = shade(params, pose)
    if backend == "cpu":
        return cpu_rasterize(params["means"], params["quats"], scales, opacities, colors, pose, k, width, height)
    from gsplat import rasterization_2dgs

    image, alpha, normals, _, distortion, median, info = rasterization_2dgs(
        means=params["means"], quats=params["quats"], scales=scales, opacities=opacities, colors=colors,
        viewmats=pose[None], Ks=k[None], width=width, height=height, render_mode="RGB+ED", distloss=True)
    return (image[0, ..., :3], image[0, ..., 3], alpha[0, ..., 0], normals[0], distortion[0, ..., 0],
            median[0, ..., 0], info)


def depth_normals(depth, pose, k):
    """World normals of the rendered surface; the border stays zero."""
    height, width = depth.shape
    y, x = torch.meshgrid(torch.arange(height, device=depth.device) + 0.5, torch.arange(width, device=depth.device) + 0.5,
                          indexing="ij")
    points = torch.stack(((x - k[0, 2]) / k[0, 0] * depth, (y - k[1, 2]) / k[1, 1] * depth, depth), -1)
    normal = torch.cross(points[1:-1, 2:] - points[1:-1, :-2], points[2:, 1:-1] - points[:-2, 1:-1], dim=-1)
    return F.pad(F.normalize(normal, dim=-1) @ pose[:3, :3], (0, 0, 1, 1, 1, 1))


def ssim(a, b):
    """Mean structural similarity, 11 px Gaussian window; images are H x W x 3 in [0, 1]."""
    x = torch.arange(11, device=a.device, dtype=a.dtype) - 5
    window = torch.exp(-x * x / (2 * 1.5 ** 2))
    window = window / window.sum()
    window = (window[:, None] * window[None]).expand(3, 1, 11, 11)
    a, b = a.permute(2, 0, 1)[None], b.permute(2, 0, 1)[None]

    def blur(t):
        return F.conv2d(t, window, groups=3)

    ma, mb = blur(a), blur(b)
    va, vb, cov = blur(a * a) - ma * ma, blur(b * b) - mb * mb, blur(a * b) - ma * mb
    return ((2 * ma * mb + 1e-4) * (2 * cov + 9e-4) / ((ma * ma + mb * mb + 1e-4) * (va + vb + 9e-4))).mean()


def initialize(points, colors, scene_scale, device):
    if len(points) < 10:
        raise ValueError("Too few sparse points to initialize the surfels.")
    spacing = torch.cat([torch.cdist(chunk, points).topk(4, largest=False).values[:, 1:].square().mean(1).sqrt()
                         for chunk in points.split(2048)]).clamp_min(1e-6 * scene_scale)
    count = len(points)
    values = {"means": points, "scales": spacing.log()[:, None].repeat(1, 3), "quats": torch.rand(count, 4),
              "opacities": torch.logit(torch.full((count,), 0.1)), "sh0": (colors - 0.5) / SH0,
              "shN": torch.zeros(count, 8, 3)}
    return torch.nn.ParameterDict({name: torch.nn.Parameter(v.to(device)) for name, v in values.items()})


def optimizers_for(params, scene_scale):
    rates = {"means": 1.6e-4 * scene_scale, "scales": 5e-3, "quats": 1e-3, "opacities": 5e-2, "sh0": 2.5e-3,
             "shN": 2.5e-3 / 20}
    return {name: torch.optim.Adam([{"params": params[name], "lr": rate, "name": name}], eps=1e-15)
            for name, rate in rates.items()}


def save_checkpoint(path, step, params, optimizers, state, elapsed):
    temporary = path.with_suffix(".tmp")
    torch.save({"step": step, "params": {n: p.detach() for n, p in params.items()}, "strategy": state,
                "optimizers": {n: o.state_dict() for n, o in optimizers.items()}, "elapsed_s": elapsed}, temporary)
    temporary.replace(path)


def train(views, k, points, colors, out, *, iterations, backend, seed=0, refine_every=100, save_every=SAVE_EVERY):
    from gsplat import DefaultStrategy

    device = "cpu" if backend == "cpu" else "cuda"
    torch.manual_seed(seed)
    training = [v for v in views if v["split"] == "train"]
    if not training:
        raise ValueError("No training images.")
    centers = torch.stack([-v["pose"][:3, :3].T @ v["pose"][:3, 3] for v in training])
    scene_scale = 1.1 * float((centers - centers.mean(0)).norm(dim=1).max())
    k = k.to(device)
    height, width = training[0]["image"].shape[:2]
    strategy = DefaultStrategy(key_for_gradient="gradient_2dgs", refine_every=refine_every,
                               refine_start_iter=min(500, iterations // 10), refine_stop_iter=iterations // 2)
    state = strategy.initialize_state(scene_scale=scene_scale)
    checkpoint = out / "checkpoint.pt"
    start, before = 0, 0.0
    if checkpoint.exists():
        saved = torch.load(checkpoint, map_location=device, weights_only=True)
        params = torch.nn.ParameterDict({n: torch.nn.Parameter(p) for n, p in saved["params"].items()})
        optimizers = optimizers_for(params, scene_scale)
        for name, value in saved["optimizers"].items():
            optimizers[name].load_state_dict(value)
        state, start, before = saved["strategy"], saved["step"], saved["elapsed_s"]
        print("Resuming at iteration {}".format(start), flush=True)
    else:
        params = initialize(points, colors, scene_scale, device)
        optimizers = optimizers_for(params, scene_scale)
    strategy.check_sanity(params, optimizers)
    generator = np.random.default_rng(seed + start)
    began, order = time.monotonic(), []
    for step in range(start, iterations):
        # The position rate decays to 1 % as in 3DGS; it follows the step, so a resumed run matches.
        optimizers["means"].param_groups[0]["lr"] = 1.6e-4 * scene_scale * 0.01 ** (step / iterations)
        if not order:
            order = generator.permutation(len(training)).tolist()
        view = training[order.pop()]
        pose, truth = view["pose"].to(device), view["image"].to(device).float() / 255
        image, depth, alpha, normals, distortion, _, info = render(params, pose, k, width, height, backend)
        loss = (1 - SSIM_WEIGHT) * (image - truth).abs().mean() + SSIM_WEIGHT * (1 - ssim(image, truth))
        if step > NORMAL_START * iterations:
            surface = depth_normals(depth, pose, k) * alpha.detach()[..., None]
            loss = loss + NORMAL_WEIGHT * (1 - (normals * surface).sum(-1).abs()).mean()
        if step > DISTORTION_START * iterations:
            loss = loss + DISTORTION_WEIGHT * distortion.mean()
        if not torch.isfinite(loss):
            raise ValueError("Training diverged at iteration {}.".format(step))
        strategy.step_pre_backward(params, optimizers, state, step, info)
        loss.backward()
        for optimizer in optimizers.values():
            optimizer.step()
            optimizer.zero_grad(set_to_none=True)
        strategy.step_post_backward(params, optimizers, state, step, info, packed=False)
        if (step + 1) % save_every == 0 or step + 1 == iterations:
            save_checkpoint(checkpoint, step + 1, params, optimizers, state, before + time.monotonic() - began)
        if step % 500 == 0:
            print("iteration {} loss {:.4f} surfels {}".format(step, loss.item(), len(params["means"])), flush=True)
    return params, before + time.monotonic() - began


@torch.no_grad()
def evaluate(params, views, k, out, backend):
    """Depth of every training view for the mesh, renders and metrics of the held-out test views."""
    device = params["means"].device
    k = k.to(device)
    for name in ("depth", "test"):
        (out / name).mkdir(exist_ok=True)
    try:
        from torchmetrics.image.lpip import LearnedPerceptualImagePatchSimilarity
        lpips = LearnedPerceptualImagePatchSimilarity(net_type="alex", normalize=True).to(device)
    except Exception as error:  # package or downloaded weights missing
        lpips = None
        print("LPIPS unavailable: {}".format(error), flush=True)
    rows = []
    for view in views:
        height, width = view["image"].shape[:2]
        image, _, alpha, _, _, median, _ = render(params, view["pose"].to(device), k, width, height, backend)
        if view["split"] != "test":
            depth = torch.where(alpha > 0.5, median, torch.zeros_like(median))
            np.save(out / "depth" / (view["name"] + ".npy"), depth.cpu().numpy().astype(np.float32))
            continue
        truth, image = view["image"].to(device).float() / 255, image.clamp(0, 1)
        row = {"image": view["name"], "psnr": float(-10 * torch.log10((image - truth).square().mean().clamp_min(1e-10))),
               "ssim": float(ssim(image, truth)), "lpips": None}
        if lpips is not None:
            row["lpips"] = float(lpips(image.permute(2, 0, 1)[None], truth.permute(2, 0, 1)[None]))
        rows.append(row)
        for suffix, array in (("render", image), ("photo", truth)):
            pixels = (array.cpu().numpy() * 255).round().astype(np.uint8)[:, :, ::-1]
            cv2.imwrite(str(out / "test" / "{}_{}.png".format(Path(view["name"]).stem, suffix)), pixels)
    return rows


@torch.no_grad()
def write_ply(params, path):
    """Standard Gaussian PLY for interactive viewers; the third axis is the flat one."""
    count = len(params["means"])
    scales = params["scales"].clone()
    scales[:, 2] = scales[:, :2].min(1).values - 7
    columns = [params["means"], torch.zeros(count, 3, device=scales.device), params["sh0"],
               params["shN"].transpose(1, 2).reshape(count, -1), params["opacities"][:, None], scales,
               F.normalize(params["quats"], dim=-1)]
    names = ["x", "y", "z", "nx", "ny", "nz"] + ["f_dc_{}".format(i) for i in range(3)] \
        + ["f_rest_{}".format(i) for i in range(24)] + ["opacity"] + ["scale_{}".format(i) for i in range(3)] \
        + ["rot_{}".format(i) for i in range(4)]
    header = "ply\nformat binary_little_endian 1.0\nelement vertex {}\n".format(count) \
        + "".join("property float {}\n".format(n) for n in names) + "end_header\n"
    path.write_bytes(header.encode() + torch.cat(columns, 1).cpu().numpy().astype("<f4").tobytes())


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("dataset", type=Path)
    parser.add_argument("output", type=Path, help="An interrupted run continues from its checkpoint.")
    parser.add_argument("--iterations", type=int, default=30000)
    parser.add_argument("--downscale", type=int, default=1)
    parser.add_argument("--backend", choices=("gsplat", "cpu"), default="gsplat")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args(argv)
    if args.iterations < 1 or args.downscale < 1:
        parser.error("Iterations and downscale must be positive.")
    if args.backend == "gsplat" and not torch.cuda.is_available():
        parser.error("gsplat needs a CUDA GPU.")
    args.output.mkdir(parents=True, exist_ok=True)
    views, k, points, colors = load_dataset(args.dataset, args.downscale)
    params, seconds = train(views, k, points, colors, args.output, iterations=args.iterations, backend=args.backend,
                            seed=args.seed)
    rows = evaluate(params, views, k, args.output, args.backend)
    write_ply(params, args.output / "point_cloud.ply")

    def mean(key):
        values = [r[key] for r in rows]
        return sum(values) / len(values) if values and None not in values else None

    report = {"method": "2dgs", "backend": args.backend, "iterations": args.iterations, "downscale": args.downscale,
              "seed": args.seed, "surfels": len(params["means"]), "train_seconds": seconds,
              "peak_gpu_memory_mb": torch.cuda.max_memory_allocated() / 2 ** 20 if args.backend == "gsplat" else None,
              "device": torch.cuda.get_device_name() if args.backend == "gsplat" else "cpu",
              "torch": torch.__version__, "test": rows, **{key: mean(key) for key in ("psnr", "ssim", "lpips")}}
    # Written last: its presence marks a complete run.
    (args.output / "metrics.json").write_text(json.dumps(report, indent=2), encoding="utf-8")
    print("PSNR {} SSIM {} LPIPS {}".format(report["psnr"], report["ssim"], report["lpips"]))


if __name__ == "__main__":
    main()

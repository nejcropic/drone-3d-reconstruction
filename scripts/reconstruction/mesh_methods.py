"""The selectable ways from posed images to a mesh. All write mesh.ply in COLMAP coordinates.

stereo and colmap estimate depth from the photographs. 2dgs fuses depth rendered from trained
surfels. sugar runs the external SuGaR repository. Isolation, repair, texture and collision shapes
are the same for every method, so only the surface differs.
"""

import json
import os
import shutil
import subprocess
import sys
import threading
import time
from pathlib import Path

import numpy as np

from scripts.reconstruction import offline_colmap

METHODS = ("2dgs", "sugar", "stereo", "colmap")
TRAINER = Path(__file__).with_name("gaussian_2dgs.py")


def run_measured(command, **options):
    """Run a command and report its duration and the peak memory used on the GPU meanwhile."""
    peak, finished = [], threading.Event()

    def sample():
        query = ["nvidia-smi", "--query-gpu=memory.used", "--format=csv,noheader,nounits"]
        while True:
            try:
                peak.append(max(map(int, subprocess.run(query, capture_output=True, text=True, check=True, timeout=10)
                                    .stdout.split())))
            except (OSError, ValueError, subprocess.SubprocessError):
                return
            if finished.wait(2):
                return

    watcher = None
    if shutil.which("nvidia-smi"):
        watcher = threading.Thread(target=sample, daemon=True)
        watcher.start()
    started = time.monotonic()
    try:
        subprocess.run(command, check=True, **options)
    finally:
        finished.set()
        if watcher:
            watcher.join()
    return {"duration_s": time.monotonic() - started, "peak_gpu_memory_mb": max(peak, default=None)}


def check(method, *, colmap="colmap", gsplat_python=None, sugar_dir=None, sugar_python=None):
    """Fail before the long COLMAP stages when the chosen method cannot run here."""
    if method not in METHODS:
        raise ValueError(f"Unknown mesh method {method}; expected one of {', '.join(METHODS)}.")
    if method == "colmap":
        if shutil.which(colmap) is None:
            raise FileNotFoundError(f"COLMAP executable not found: {colmap}")
        text = subprocess.run([colmap, "-h"], capture_output=True, text=True).stdout
        if "without CUDA" in text:
            raise ValueError("This COLMAP was built without CUDA, which dense reconstruction needs.")
    elif method == "2dgs":
        probe = "import cv2, gsplat, torch; assert torch.cuda.is_available(), 'no CUDA GPU'; print(gsplat.__version__)"
        result = subprocess.run([gsplat_python or sys.executable, "-c", probe], capture_output=True, text=True)
        if result.returncode:
            raise ValueError("2dgs needs a Python with gsplat, OpenCV and a CUDA GPU (reconstruction.gsplat_python): "
                             + result.stderr.strip()[-300:])
    elif method == "sugar":
        if os.name == "nt":
            raise ValueError("SuGaR uses POSIX shell commands; run it in Linux or WSL2.")
        if sugar_dir is None or not (Path(sugar_dir) / "train_full_pipeline.py").is_file():
            raise FileNotFoundError("Set reconstruction.sugar_dir to the SuGaR repository.")
        if sugar_python is None or not Path(sugar_python).is_file():
            raise FileNotFoundError("Set reconstruction.sugar_python to Python of the SuGaR environment.")


def object_quality(views, folder, bounds):
    """PSNR and SSIM of the test renders inside the projected object box; the background otherwise dominates."""
    import cv2
    from skimage.metrics import structural_similarity

    corners = np.array(np.meshgrid(*np.reshape(bounds, (2, 3)).T)).reshape(3, -1).T
    scores = []
    for view in views:
        camera = corners @ view.rotation.T + view.translation
        if camera[:, 2].min() <= 0:
            continue
        pixel = np.rint((camera @ view.k.T)[:, :2] / camera[:, 2:]).astype(int)
        (left, top), (right, bottom) = np.clip(pixel.min(axis=0), 0, view.size), np.clip(pixel.max(axis=0), 0, view.size)
        if min(right - left, bottom - top) < 7:  # SSIM window; the object is outside this image
            continue
        render, photo = (cv2.imread(str(folder / f"{view.name}_{kind}.png"))[top:bottom, left:right]
                         for kind in ("render", "photo"))
        error = np.mean((render.astype(float) - photo) ** 2)
        scores.append((10 * np.log10(255 ** 2 / max(error, 1e-4)), structural_similarity(photo, render, channel_axis=2)))
    if not scores:
        return {"object_test_images": 0, "object_psnr": None, "object_ssim": None}
    psnr, ssim = np.mean(scores, axis=0)
    return {"object_test_images": len(scores), "object_psnr": float(psnr), "object_ssim": float(ssim)}


def surfels(work, out, alignment, bounds, *, gsplat_python=None, iterations=30000, backend="gsplat", downscale=1):
    """Train 2D Gaussian surfels and fuse their median depth. Training resumes after an interruption."""
    import trimesh

    from scripts.reconstruction.surface_fusion import View, fuse, metric_views, to_colmap

    dataset, run = work / "dataset", work / f"surfels-{iterations}"
    if not (run / "metrics.json").is_file():
        subprocess.run([gsplat_python or sys.executable, str(TRAINER), str(dataset), str(run), "--iterations",
                        str(iterations), "--backend", backend, "--downscale", str(downscale)], check=True)
    metrics = json.loads((run / "metrics.json").read_text(encoding="utf-8"))
    if metrics["downscale"] != downscale or metrics["backend"] != backend:
        raise ValueError("The existing surfel training used other settings; remove or rename its folder.")
    data = json.loads((dataset / "transforms.json").read_text(encoding="utf-8"))
    k = np.array([[data["fl_x"], 0, data["cx"]], [0, data["fl_y"], data["cy"]], [0, 0, 1]], dtype=float)
    k[:2] /= downscale
    k[:2, 2] -= 0.5  # COLMAP pixel centres to array indices
    views = []
    for frame in data["frames"]:
        path = run / "depth" / (Path(frame["file_path"]).name + ".npy")
        if path.is_file():  # held-out test views have none
            pose = np.linalg.inv(np.array(frame["transform_matrix"]) @ np.diag([1.0, -1, -1, 1]))
            height, width = np.load(path, mmap_mode="r").shape
            views.append(View(str(path), k, pose[:3, :3], pose[:3, 3], (width, height)))
    test_views = [View(Path(f["file_path"]).stem, k, pose[:3, :3], pose[:3, 3], views[0].size)
                  for f in data["frames"] if f["file_path"] in data["test_filenames"]
                  for pose in [np.linalg.inv(np.array(f["transform_matrix"]) @ np.diag([1.0, -1, -1, 1]))]]
    region = object_quality(metric_views(test_views, alignment), run / "test", bounds)
    vertices, faces, info = fuse(metric_views(views, alignment),
                                 lambda view: alignment["scale_m"] * np.load(view.name), bounds)
    trimesh.Trimesh(to_colmap(vertices, alignment), faces, process=False).export(out / "mesh.ply")
    return {**info, **region, "training": {key: metrics[key] for key in metrics if key != "test"},
            "gaussians": str(run / "point_cloud.ply")}


def sugar(source, model, work, out, sugar_dir, sugar_python):
    """Run SuGaR on the training images only and keep its refined mesh."""
    import pycolmap
    import trimesh

    data = json.loads((work / "dataset/transforms.json").read_text(encoding="utf-8"))
    names = [Path(n).name for split in ("train", "val") for n in data[f"{split}_filenames"]]
    scene = out / "scene"
    reduced = out / "training_model"
    reduced.mkdir()
    reconstruction = pycolmap.Reconstruction(model)
    for image in list(reconstruction.images.values()):
        if image.has_pose and image.name not in names:
            reconstruction.deregister_frame(image.frame_id)
    reconstruction.write(reduced)
    pycolmap.undistort_images(scene, reduced, source, image_names=names)
    # 3DGS expects images/ and sparse/0; the undistorter writes sparse/ directly.
    files = list((scene / "sparse").iterdir())
    (scene / "sparse/0").mkdir()
    for path in files:
        path.rename(scene / "sparse/0" / path.name)
    sugar_dir, python = Path(sugar_dir).resolve(), Path(sugar_python).absolute()
    unique = scene.rename(out / f"scene-{work.parent.name}-{os.getpid()}")  # SuGaR names its outputs after this folder
    # The repository starts further "python" processes and ignores their exit codes.
    environment = {**os.environ, "PATH": f"{python.parent}{os.pathsep}{os.environ.get('PATH', '')}"}
    usage = run_measured([str(python), "train_full_pipeline.py", "-s", str(unique), "-r", "dn_consistency",
                          "--high_poly", "True", "--export_obj", "True", "--eval", "False"],
                         cwd=sugar_dir, env=environment)
    found = sorted((sugar_dir / "output/refined_mesh" / unique.name).glob("*.obj"))
    if len(found) != 1:
        raise RuntimeError("SuGaR finished without exactly one refined mesh; read its console output.")
    trimesh.load_mesh(found[0], process=False).export(out / "mesh.ply")
    return {**usage, "sugar_mesh": str(found[0])}


def build(method, source, model, work, out, alignment, bounds, *, colmap="colmap", gsplat_python=None,
          surfel_iterations=30000, sugar_dir=None, sugar_python=None):
    started = time.monotonic()
    if method in ("stereo", "2dgs") and (bounds is None or alignment is None):
        raise ValueError(f"{method} needs --bounds and a completed align stage.")
    if method == "colmap":
        result = offline_colmap.dense(source, model, out, colmap)
    elif method == "stereo":
        from scripts.reconstruction.stereo_dense import dense

        result = dense(source, model, out, alignment, bounds)
    elif method == "2dgs":
        result = surfels(work, out, alignment, bounds, gsplat_python=gsplat_python, iterations=surfel_iterations)
    elif method == "sugar":
        result = sugar(source, model, work, out, sugar_dir, sugar_python)
    else:
        raise ValueError(f"Unknown mesh method: {method}")
    return {"duration_s": time.monotonic() - started, **result, "method": method}

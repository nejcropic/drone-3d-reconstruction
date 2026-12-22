"""Selectable mesh methods, their shared fusion and the comparison with a reference model."""

import json
import shutil
import sys
from pathlib import Path

import numpy as np
import pytest

from drone_capture.config import load_reconstruction_config
from scripts.reconstruction import mesh_methods, process_orbit, reconstruct
from scripts.reconstruction.offline_mesh import isolate
from scripts.reconstruction.surface_fusion import View, fuse, metric_views, to_colmap

ALIGNMENT = {"scale_m": 0.4, "rotation": [[0, 0, 1], [1, 0, 0], [0, 1, 0]], "translation_m": [1.0, 2.0, 3.0],
             "mujoco_from_optitrack": [[1, 0, 0], [0, 0, -1], [0, 1, 0]]}


def looking_at(center, target, size=(160, 120), focal=150.0):
    forward = (target - center) / np.linalg.norm(target - center)
    right = np.cross(forward, [0, 0, 1.0])
    right /= np.linalg.norm(right)
    rotation = np.stack((right, np.cross(forward, right), forward))
    k = np.array([[focal, 0, size[0] / 2], [0, focal, size[1] / 2], [0, 0, 1]])
    return View(str(center), k, rotation, -rotation @ center, size)


def test_metric_views_and_mesh_return_use_the_same_transform():
    view = View("a", np.eye(3), np.eye(3), np.array([0.1, 0.2, 0.3]), (10, 10))
    point = np.array([[0.5, -0.4, 2.0]])
    s, r, t, z = (np.asarray(ALIGNMENT[k]) for k in ("scale_m", "rotation", "translation_m", "mujoco_from_optitrack"))
    world = (s * point @ r.T + t) @ z.T
    (metric,) = metric_views([view], ALIGNMENT)
    np.testing.assert_allclose(world @ metric.rotation.T + metric.translation,
                               s * (point @ view.rotation.T + view.translation), atol=1e-12)
    np.testing.assert_allclose(to_colmap(world, ALIGNMENT), point, atol=1e-12)


def test_fusion_recovers_a_sphere_from_depth():
    pytest.importorskip("skimage")
    radius, target = 0.1, np.array([0.3, -0.2, 1.0])
    views = [looking_at(target + 0.6 * np.array([np.cos(a), np.sin(a), h]), target)
             for a in np.arange(8) * np.pi / 4 for h in (-0.6, 0.6)]

    def depth(view):
        x, y = np.meshgrid(np.arange(view.size[0]), np.arange(view.size[1]))
        ray = np.stack(((x - view.k[0, 2]) / view.k[0, 0], (y - view.k[1, 2]) / view.k[1, 1], np.ones(x.shape)), -1)
        center = view.rotation @ target + view.translation
        a, b, c = (ray ** 2).sum(-1), ray @ center, center @ center - radius ** 2
        root = b * b - a * c
        return np.where(root > 0, (b - np.sqrt(np.maximum(root, 0))) / a, 2.0)

    vertices, faces, info = fuse(views, depth, [*(target - 0.13), *(target + 0.13)], grid=52)
    distance = np.linalg.norm(vertices - target, axis=1)
    assert abs(distance.mean() - radius) < 0.001 and distance.std() < info["voxel_m"] / 2
    # One wrong depth map hides free space that a single other view sees; that is no solid volume.
    few = [views[0], views[4], views[8]]
    noisy, _, _ = fuse(few, lambda view: np.full(view.size[::-1], 0.4) if view is few[0] else depth(view),
                       [*(target - 0.13), *(target + 0.13)], grid=52)
    assert np.median(np.abs(np.linalg.norm(noisy - target, axis=1) - radius)) < info["voxel_m"]
    with pytest.raises(ValueError, match="No surface"):
        fuse(views, lambda view: np.zeros(view.size[::-1]), [*(target - 0.13), *(target + 0.13)], grid=20)


def test_isolation_keeps_the_largest_surface_not_the_most_faces():
    trimesh = pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    table = trimesh.creation.box((1, 1, 0.1))
    speck = trimesh.creation.icosphere(3, 0.01).apply_translation((0, 0, 1))
    mesh, info = isolate(trimesh.util.concatenate([speck, table, speck.copy().apply_translation((0, 1, 0))]), None)
    assert info["components"] == 3 and len(mesh.faces) == 12
    assert mesh.extents == pytest.approx((1, 1, 0.1))


def test_comparison_registers_rigidly_and_keeps_scale_error():
    trimesh = pytest.importorskip("trimesh")
    pytest.importorskip("scipy")
    from scripts.reconstruction.evaluate_mesh import compare

    reference = trimesh.util.concatenate([trimesh.creation.box([0.2, 0.1, 0.06]),
                                          trimesh.creation.box([0.05, 0.05, 0.1], trimesh.transformations.translation_matrix([0.06, 0.02, 0.05]))])
    moved = reference.copy()
    moved.apply_transform(trimesh.transformations.rotation_matrix(2.0, [0, 0, 1]))
    moved.apply_translation([1.0, -2.0, 0.5])
    exact = compare(moved, reference)
    assert exact["f_score_2mm"] > 0.99 and exact["chamfer_m"] < 0.001
    moved.apply_scale(1.1)
    scaled = compare(moved, reference)
    assert scaled["f_score_2mm"] < 0.7 and scaled["size_m"][2] == pytest.approx(1.1 * reference.extents[2])


def test_switching_method_keeps_cameras_and_restores_the_earlier_mesh(tmp_path):
    def finish(method):
        report = process_orbit.load(tmp_path / "quality.json")
        for stage in ("dense", "export", "validate"):
            (tmp_path / stage).mkdir()
            (tmp_path / stage / "which").write_text(method)
            report[stage] = {"method": method}
        process_orbit.save(tmp_path / "quality.json", report)

    process_orbit.save(tmp_path / "quality.json", {"sparse": {"points": 1}})
    process_orbit.select_mesh_method(tmp_path, "stereo")
    finish("stereo")
    process_orbit.select_mesh_method(tmp_path, "2dgs")
    report = process_orbit.load(tmp_path / "quality.json")
    assert set(report) == {"sparse", "other_meshes"} and not (tmp_path / "dense").exists()
    finish("2dgs")
    process_orbit.select_mesh_method(tmp_path, "stereo")
    report = process_orbit.load(tmp_path / "quality.json")
    assert report["dense"]["method"] == "stereo" and (tmp_path / "export/which").read_text() == "stereo"
    assert set(report["other_meshes"]) == {"2dgs"} and (tmp_path / "mesh-2dgs/dense/which").read_text() == "2dgs"


def test_unusable_methods_are_rejected_before_reconstruction(tmp_path):
    with pytest.raises(FileNotFoundError, match="COLMAP"):
        mesh_methods.check("colmap", colmap="no-such-colmap")
    with pytest.raises(ValueError, match="gsplat_python"):
        mesh_methods.check("2dgs", gsplat_python=sys.executable)
    with pytest.raises((FileNotFoundError, ValueError), match="sugar_dir|WSL2"):
        mesh_methods.check("sugar", sugar_dir=tmp_path)
    mesh_methods.check("stereo")


def test_shipped_and_invalid_configuration(tmp_path):
    assert load_reconstruction_config(Path("config.yaml"))["mesh_method"] in mesh_methods.METHODS
    path = tmp_path / "config.yaml"
    path.write_text("drone: {}")
    assert load_reconstruction_config(path)["mesh_method"] == "stereo"
    for text in ("{mesh_method: other}", "{mesh_metod: 2dgs}", "{max_faces: 0}", "{gsplat_python: 3}"):
        path.write_text("reconstruction: " + text)
        with pytest.raises(ValueError):
            load_reconstruction_config(path)


def test_interrupted_splatfacto_training_resumes_from_newest_checkpoint(tmp_path):
    assert reconstruct.resume_training(tmp_path, None) == []
    folder = tmp_path / "train-failed-1/x/splatfacto/date/nerfstudio_models"
    folder.mkdir(parents=True)
    for step in (1999, 3999):
        (folder / f"step-{step:09d}.ckpt").touch()
    assert reconstruct.resume_training(tmp_path, 10000) == ["--load-dir", folder, "--max-num-iterations", "6000"]
    assert reconstruct.resume_training(tmp_path, 4000)[-1] == "2000"


def test_surfel_trainer_learns_resumes_and_uses_the_gsplat_interface(tmp_path):
    torch = pytest.importorskip("torch")
    gsplat = pytest.importorskip("gsplat")
    import inspect

    from scripts.reconstruction import gaussian_2dgs as surfel

    # The GPU call cannot run in tests, so at least its arguments must exist in the installed version.
    names = set(inspect.signature(gsplat.rasterization_2dgs).parameters)
    assert {"means", "quats", "scales", "opacities", "colors", "viewmats", "Ks", "render_mode", "distloss"} <= names

    # One large tilted surfel: every pixel must see the exact depth of its plane.
    half = np.deg2rad(20) / 2
    _, depth, alpha, normal, _, median, _ = (torch.as_tensor(v).detach() if not isinstance(v, dict) else v for v in surfel.cpu_rasterize(
        torch.tensor([[0.0, 0, 2]]), torch.tensor([[np.cos(half), 0, np.sin(half), 0]], dtype=torch.float32),
        torch.full((1, 3), 5.0), torch.tensor([0.99]), torch.ones(1, 3), torch.eye(4),
        torch.tensor([[30.0, 0, 12], [0, 30, 12], [0, 0, 1]]), 24, 24))
    n = np.array([np.sin(2 * half), 0, np.cos(2 * half)])
    ray = (np.arange(24) + 0.5 - 12) / 30
    np.testing.assert_allclose(median[5], 2 * n[2] / (ray * n[0] + n[2]), rtol=1e-5)
    np.testing.assert_allclose(depth, median, rtol=1e-5)
    np.testing.assert_allclose(normal[5, 5] / alpha[5, 5], -n, atol=1e-5)

    torch.manual_seed(0)
    torch.set_num_threads(1)  # tiny tensors; more threads only wait for each other
    points = torch.rand(300, 3) * torch.tensor([1.0, 1.0, 0.0]) + torch.tensor([-0.5, -0.5, 2.0])
    colors = (torch.stack((points[:, 0], points[:, 1], points[:, 0] * 0), 1) + 0.5).clamp(0, 1)
    k = torch.tensor([[30.0, 0, 12], [0, 30, 12], [0, 0, 1]])
    y, x = torch.meshgrid(torch.arange(24) + 0.5, torch.arange(24) + 0.5, indexing="ij")
    views = []
    for i, shift in enumerate((-0.2, 0.0, 0.2, 0.1)):
        # A plane at z = 2 with a linear colour, seen by laterally shifted cameras.
        world = torch.stack((2 * (x - 12) / 30 - shift, 2 * (y - 12) / 30), -1)
        image = torch.cat((world + 0.5, torch.zeros(24, 24, 1)), -1).clamp(0, 1)
        pose = torch.eye(4)
        pose[0, 3] = shift
        views.append({"name": f"{i}.png", "split": "test" if i == 3 else "train",
                      "image": (image * 255).round().to(torch.uint8), "pose": pose})
    before = surfel.initialize(points, colors, 0.3, "cpu")
    first = surfel.evaluate(before, views, k, tmp_path, "cpu")[0]["psnr"]
    surfel.train(views, k, points, colors, tmp_path, iterations=40, backend="cpu", refine_every=10, save_every=20)
    params, _ = surfel.train(views, k, points, colors, tmp_path, iterations=80, backend="cpu", refine_every=10)
    row = surfel.evaluate(params, views, k, tmp_path, "cpu")[0]
    assert row["psnr"] > first + 3
    depth = np.load(tmp_path / "depth/1.png.npy")[4:-4, 4:-4]
    assert np.median(np.abs(depth[depth > 0] - 2)) < 0.05
    surfel.write_ply(params, tmp_path / "cloud.ply")
    header = (tmp_path / "cloud.ply").read_bytes().split(b"end_header\n")[0].decode()
    assert f"element vertex {len(params['means'])}" in header and "f_rest_23" in header


def textured_plane():
    """Exact photographs of a printed 0.4 x 0.3 m board in the plane y = 0, facing -Y."""
    import cv2

    rng = np.random.default_rng(1)
    board = sum(cv2.resize(rng.integers(0, 85, (300 // n, 400 // n, 3), np.uint8), (400, 300), interpolation=cv2.INTER_CUBIC)
                for n in (4, 10, 25))
    views, images = [], {}
    for x in (-0.12, -0.06, 0.0, 0.06, 0.12):
        view = looking_at(np.array([x, -0.6, 0.02]), np.zeros(3), size=(640, 480), focal=600.0)
        # Board pixel (u, v) lies at (u - 199.5, 0, 149.5 - v) mm.
        to_world = np.array([[0.001, 0, -0.1995], [0, 0, 0], [0, -0.001, 0.1495]])
        h = view.k @ (view.rotation @ to_world + view.translation[:, None] @ [[0, 0, 1.0]])
        images[view.name] = cv2.warpPerspective(board, h, view.size)
        views.append(view)
    return board, views, images


def test_stereo_depth_matches_a_known_plane():
    from scripts.reconstruction.stereo_dense import pair_depth, partners

    _, views, images = textured_plane()
    bounds = [-0.15, -0.04, -0.1, 0.15, 0.04, 0.1]
    view = views[1]
    chosen = partners(view, views, np.zeros(3))
    assert {o.name for o in chosen} <= {v.name for v in views} - {view.name} and len(chosen) == 3
    for other in (views[0], views[3]):  # partner on either side
        depth = pair_depth(view, other, images[view.name], images[other.name], bounds)
        y, x = np.nonzero(depth)
        z = depth[y, x]
        points = np.column_stack(((x - view.k[0, 2]) / view.k[0, 0] * z, (y - view.k[1, 2]) / view.k[1, 1] * z, z))
        world = (points - view.translation) @ view.rotation
        inside = (np.abs(world[:, 0]) < 0.14) & (np.abs(world[:, 2]) < 0.09)
        assert inside.sum() > 30000 and np.median(np.abs(world[inside, 1])) < 0.002  # 0.2 px


def test_baked_texture_reproduces_the_photographed_board(tmp_path, monkeypatch):
    trimesh = pytest.importorskip("trimesh")
    pytest.importorskip("xatlas")
    import cv2

    from scripts.reconstruction import stereo_dense, texture

    board, views, images = textured_plane()
    monkeypatch.setattr(stereo_dense, "undistorted_views", lambda source, model: (views, lambda v: images[v.name]))
    identity = {"scale_m": 1.0, "rotation": np.eye(3), "translation_m": np.zeros(3), "mujoco_from_optitrack": np.eye(3)}
    # The front face lies in the board plane; the other faces are not photographed.
    mesh = trimesh.creation.box([0.3, 0.05, 0.2], trimesh.transformations.translation_matrix([0, 0.025, 0]))
    vertices, faces, uv, info = texture.bake(mesh, None, None, identity, tmp_path / "t.png", size=512)
    image = cv2.imread(str(tmp_path / "t.png"))
    rows, columns, points, normals = texture.texels(vertices, faces, uv, 512)
    front = normals[:, 1] < -0.99
    expected = cv2.remap(board, (points[front, 0] * 1000 + 199.5).astype(np.float32)[None, :20000],
                         (149.5 - points[front, 2] * 1000).astype(np.float32)[None, :20000], cv2.INTER_LINEAR)[0]
    baked = image[rows[front], columns[front]][:20000]
    assert np.corrcoef(baked.ravel(), expected.ravel())[0, 1] > 0.95
    assert info["photographed_fraction"] == pytest.approx(front.mean(), abs=0.02)

import csv
import json
from pathlib import Path

import numpy as np
import pytest

from scripts.reconstruction.offline_alignment import Z_UP, align, robust_similarity
from scripts.reconstruction.reconstruct import main


def orbit():
    angles = np.arange(20) * np.pi / 10
    x = np.column_stack((np.cos(angles), np.sin(angles), np.zeros_like(angles)))
    return x, 0.4 * x @ Z_UP.T + [1, 2, 3]


def test_consensus():
    x, y = orbit()
    y[:4] += 1
    (scale, rotation, offset), mask, _ = robust_similarity(x, y, 0.03)
    assert scale == pytest.approx(0.4)
    np.testing.assert_allclose(rotation, Z_UP, atol=1e-10)
    np.testing.assert_allclose(offset, [1, 2, 3])
    assert mask.tolist() == [False] * 4 + [True] * 16
    np.testing.assert_equal(Z_UP @ [0, 1, 0], [0, 0, 1])


@pytest.mark.parametrize("case", ["insufficient", "collinear", "bad", "tiny", "invalid", "repeated", "reflection"])
def test_invalid_alignment(case):
    x, y = orbit()
    if case == "collinear":
        x[:, 1] = 0
    if case == "insufficient":
        x, y = x[:5], y[:5]
    if case == "bad":
        y[::2] += [1, 2, 3]
    if case == "tiny":
        y *= 0.001
    if case == "invalid":
        y[1, 2] = np.nan
    if case == "repeated":
        x, y = np.tile(x[::5], (5, 1)), np.tile(y[::5], (5, 1))
    if case == "reflection":
        x[:, 2] = np.arange(20) % 2
        y = x * [1, 1, -1]
    with pytest.raises(ValueError):
        robust_similarity(x, y, 0.03)


def inputs(tmp_path):
    x, y = orbit()
    work = tmp_path / "run"
    work.mkdir()
    centers = {str(i): p.tolist() for i, p in enumerate(x)}
    (work / "quality.json").write_text(json.dumps({"dataset": {"centers": centers}}))
    camera = tmp_path / "poses.csv"
    with camera.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["filename", "pose_matched", "pose_frame", "x_m", "y_m", "z_m"])
        for i in reversed(range(len(y))):
            writer.writerow([i, True, "camera", *y[i]])
    return str(work), camera, centers


def test_resume_and_preserve(tmp_path):
    work, camera, centers = inputs(tmp_path)
    original = camera.read_bytes()
    main([work, "align", "--camera-csv", str(camera)])
    assert json.loads((Path(work) / "quality.json").read_text())["align"]["inliers"] == 20
    with pytest.raises(FileExistsError):
        main([work, "align"])
    with pytest.raises(SystemExit):
        main([work, "sparse", "--images", str(tmp_path)])
    assert original == camera.read_bytes()
    with camera.open("a") as stream:
        stream.write("1,True,camera,1,2,3\n")
    with pytest.raises(ValueError, match="Duplicate"):
        align(centers, camera, 0.03)
    camera.write_bytes(original.replace(b"camera", b"rigid_body"))
    with pytest.raises(ValueError, match="extrinsics"):
        align(centers, camera, 0.03)


def test_failed_stage(tmp_path):
    work, camera, _ = inputs(tmp_path)
    original = camera.read_bytes()
    camera.write_text("filename,pose_matched\n")
    with pytest.raises(ValueError, match="Too few"):
        main([work, "align", "--camera-csv", str(camera)])
    assert json.loads((Path(work) / "quality.json").read_text())["failure"]["stage"] == "align"
    camera.write_bytes(original)
    main([work, "align", "--camera-csv", str(camera)])
    assert "failure" not in json.loads((Path(work) / "quality.json").read_text())


def test_external_stages(tmp_path, monkeypatch):
    work, _, _ = inputs(tmp_path)
    path = Path(work) / "quality.json"
    path.write_text(json.dumps({"dataset": {}, "sparse": {"source": str(tmp_path), "model": 2}}))
    dataset = Path(work) / "dataset"
    (dataset / "images").mkdir(parents=True)
    names = [f"images/{split}.png" for split in ("train", "val", "test")]
    for name in names:
        (dataset / name).touch()
    (dataset / "transforms.json").write_text(json.dumps({
        "frames": [{"file_path": name} for name in names],
        **{f"{split}_filenames": [name] for split, name in zip(("train", "val", "test"), names)},
    }))
    calls = []

    def execute(command, *, check):
        assert check
        calls.append(command[1])
        if command[0] == "ns-train":
            (command[command.index("--output-dir") + 1] / "config.yml").touch()
        if command[0] == "ns-export":
            assert command[command.index("--load-config") + 1].exists()
            (command[-1] / "splats.ply").touch()
        if command[1] == "poisson_mesher":
            command[-1].write_bytes(b"mesh")

    monkeypatch.setattr("subprocess.run", execute)
    main([work, "train", "gaussian", "dense"])
    assert calls == [
        "splatfacto",
        "gaussian-splat",
        "image_undistorter",
        "patch_match_stereo",
        "stereo_fusion",
        "poisson_mesher",
    ]
    assert json.loads(path.read_text())["dense"]["bytes"] == 4


def test_metric_export(tmp_path):
    trimesh = pytest.importorskip("trimesh")
    pytest.importorskip("mujoco")
    pytest.importorskip("coacd")
    from scripts.reconstruction.offline_mesh import validate

    work, camera, _ = inputs(tmp_path)
    mesh = tmp_path / "box.ply"
    trimesh.creation.box(extents=[0.3, 0.175, 0.1]).export(mesh)
    main(
        [
            work,
            "align",
            "export",
            "validate",
            "--camera-csv",
            str(camera),
            "--mesh",
            str(mesh),
            "--size-m",
            "0.12",
            "0.07",
            "0.04",
        ]
    )
    info = json.loads((Path(work) / "quality.json").read_text())
    np.testing.assert_allclose(info["export"]["center_m"], [1, -3, 2])
    assert info["validate"]["collision_probe"]
    with pytest.raises(ValueError, match="reference"):
        validate(Path(work) / "export/model.xml", info["export"], [1, 1, 1], 0.005)

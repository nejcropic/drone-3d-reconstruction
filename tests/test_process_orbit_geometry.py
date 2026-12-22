"""Real selection, synchronization, Sim(3) and mesh export on known synthetic geometry."""

import csv
import json
from pathlib import Path

import cv2
import numpy as np
import pytest

from scripts.reconstruction import offline_colmap

from scripts.reconstruction import offline_mesh, texture

from scripts.reconstruction import process_orbit
from scripts.reconstruction.synchronize_video import synchronize


def synthetic_session(folder):
    frames = folder / "frames"
    frames.mkdir(parents=True)
    rng = np.random.default_rng(12)
    centers = {}
    with (folder / "frames.csv").open("w", newline="") as f, (folder / "poses.csv").open("w", newline="") as p:
        fw, pw = csv.writer(f), csv.writer(p)
        fw.writerow(("filename", "observed_monotonic_seconds"))
        pw.writerow(("rigid_body_id", "frame_number", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw",
                     "tracking_valid", "reported_tracking_valid", "source_timestamp_seconds",
                     "received_monotonic_seconds", "session_generation"))
        for i in range(24):
            angle = i * np.pi / 12
            x, z = np.cos(angle), np.sin(angle)
            name = f"{i:02}.jpg"
            image = rng.integers(0, 256, (48, 64, 3), dtype=np.uint8)
            assert cv2.imwrite(str(frames / name), image)
            stamp = i + .125
            fw.writerow((name, stamp))
            # Two valid frames at the same host timestamp except one ambiguous group.
            for k in range(2):
                valid = int(not (i == 3 and k == 0))
                pw.writerow((15, 2*i+k, .6*x, 1., .6*z, 0, 0, 0, 1, valid, valid,
                             stamp+k*.001, stamp, 1))
            centers[name] = [1.5*x, 0., 1.5*z]
        (frames / "99.jpg").write_bytes((frames / "00.jpg").read_bytes())
        (frames / "98.jpg").write_bytes(b"corrupt")
    (folder / "result.json").write_text(json.dumps({"synthetic": True, "landing_confirmed": False,
        "reference_completed": False, "settings": {"center_xz_m": [0, 0]}}), encoding="utf-8")
    return centers


def test_geometry_pipeline(tmp_path, monkeypatch):
    trimesh = pytest.importorskip("trimesh")
    pytest.importorskip("coacd")
    source = tmp_path / "session"
    centers = synthetic_session(source)
    cal = tmp_path / "cal.json"
    cal.write_text(json.dumps({"relative_delay_seconds": 0., "translation_body_m": [.01, .02, 0.],
                               "quaternion_body_from_camera_xyzw": [0., 0., 0., 1.]}), encoding="utf-8")
    mesh = tmp_path / "box.ply"
    trimesh.creation.box(extents=[.3, .1, .175]).export(mesh)
    # Known analytic centers replace unavailable COLMAP; geometry downstream is real.
    monkeypatch.setattr(offline_colmap, "sparse", lambda source, out, stride, **_: {"source": str(source), "model": 0})
    monkeypatch.setattr(offline_colmap, "dataset", lambda source, model, out, **_: {"centers": centers})
    monkeypatch.setattr(texture, "bake", lambda *a: None)  # random images have no texture to project
    monkeypatch.setattr(offline_mesh, "validate", lambda *a: {"fixture_only": True})
    work = tmp_path / "work"
    report = process_orbit.process(source, work, profile="metric", calibration=cal, mesh=mesh,
                                    bounds=[-.2, -.2, .8, .2, .2, 1.2], size_m=[.12, .07, .04])
    selection = process_orbit.load(work / "selection/summary.json")
    assert selection["usable_images"] == 24 and selection["pose_matches"] == 23
    assert selection["exact_duplicates"] == selection["unreadable_frames"] == 1
    assert report["sync"] == {"frames": 24, "matched": 23}
    assert report["align"]["inliers"] == 23
    assert report["align"]["scale_m"] == pytest.approx(.4)
    assert report["align"]["inlier_rmse_m"] < 1e-12
    assert report["export"]["size_m"] == pytest.approx([.12, .07, .04])
    assert report["export"]["center_m"] == pytest.approx([.01, 0., 1.02])
    for name in ("model.xml", "visual.obj", "collision_00.obj"):
        assert (work / "reconstruction/export" / name).is_file()
    with (work / "reconstruction/sync/camera.csv").open() as stream:
        rows = {r["filename"]: r for r in csv.DictReader(stream)}
    assert rows["03.jpg"]["pose_matched"] == "False"
    assert rows["00.jpg"]["pose_frame"] == "camera"
    assert float(rows["00.jpg"]["x_m"]) == pytest.approx(.61)


def test_coalescing_remains_explicit(tmp_path):
    source = tmp_path / "session"
    synthetic_session(source)
    with pytest.raises(ValueError, match="strictly increasing"):
        synchronize(source / "poses.csv", source / "frames.csv", tmp_path / "sync.csv", relative_delay_seconds=0.)
    with pytest.raises(ValueError, match="cannot be combined"):
        synchronize(source / "poses.csv", source / "frames.csv", tmp_path / "sync.csv", relative_delay_seconds=0.,
                    source_clock=True, coalesce_receive_times=True)

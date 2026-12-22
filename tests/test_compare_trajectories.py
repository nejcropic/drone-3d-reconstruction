import json

import numpy as np
import pytest

from scripts.simulation import compare_trajectories as study


def test_camera_sees_only_the_facing_side_inside_the_image():
    points = np.array([[0.1, 0.8, 0], [-0.1, 0.8, 0], [0.1, 2.0, 0]])
    normals = np.array([[1.0, 0, 0], [-1.0, 0, 0], [1.0, 0, 0]])
    # At +X of the object the nose must point to -X, which is yaw 180 deg.
    assert study.visible(np.array([0.6, 0.9, 0]), 180, points, normals).tolist() == [True, False, False]
    assert not study.visible(np.array([0.6, 0.9, 0]), 0, points, normals).any()


def test_report_flags_paths_that_exceed_the_flight_time(tmp_path):
    study.main([str(tmp_path / "out"), "--object-y-m", "0.45", "0.75"])
    paths = json.loads((tmp_path / "out/trajectories.json").read_text())["paths"]
    assert paths["stacked_circles"]["duration_s"] > 2 * paths["circle"]["duration_s"] - 15
    assert paths["circle"]["fits_flight_time"] and not paths["stacked_circles"]["fits_flight_time"]
    assert paths["stacked_circles"]["covered_surface_fraction"] >= paths["circle"]["covered_surface_fraction"]
    assert all(p["min_object_clearance_m"] == pytest.approx(0.45, abs=0.002) for p in paths.values())
    assert (tmp_path / "out/trajectories.html").is_file()

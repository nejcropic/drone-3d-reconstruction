import csv
import json
import math

import pytest
from PIL import Image

from drone_capture.models import OptiTrackSampleState, OptiTrackSnapshot, RC
from drone_capture.trajectory import CaptureWaypoint, TimedTrajectory, plan_capture_trajectory
from scripts.simulation.evaluate_tracking import Result, pose
from scripts.simulation import simulate_orbit
from scripts.simulation.simulate_orbit import run_orbit


def rows(path):
    with path.open(newline="", encoding="utf-8") as stream:
        return list(csv.DictReader(stream))


def circle():
    return list(plan_capture_trajectory(pattern="stacked_circles", center_xz_m=(0., 0.),
                                       radius_m=1., heights_y_m=(0.6, 1.0), view_count=60))


@pytest.mark.parametrize("ramp", [0, 0.1, 1, 100])
def test_waypoint_times_match_reference(ramp):
    points = [CaptureWaypoint(x, 1, 0, 1, 0, True) for x in (0, 0, 0.001, 0.05, 0.099, 0.1)]
    path = TimedTrajectory(points, speed_m_s=0.1, yaw_rate_deg_s=5, ramp_seconds=ramp)
    assert len(path.waypoint_times) == len(points)
    for t, p in zip(path.waypoint_times, points):
        assert path.at(t).position == pytest.approx((p.x_m, p.y_m, p.z_m))
    assert path.waypoint_times[-1] == pytest.approx(path.duration)


def test_full_orbit_exports_images_and_matching_poses(tmp_path):
    output = tmp_path / "orbit"
    result = run_orbit(circle(), output)
    assert result["outcome"] == "completed"
    assert result["saved_views"] == 60
    flight = {r["elapsed"]: r for r in rows(output / "flight.csv")}
    captures = rows(output / "capture_metadata.csv")
    assert len(captures) == 60
    assert len({r["frame_number"] for r in captures}) == 60
    for r in captures:
        assert r["synthetic"] == r["accepted"] == r["write_success"] == "True"
        f = flight[r["circle_elapsed_s"]]
        assert f["tracking_valid"] == "True"
        assert f["frame_number"] == r["frame_number"]
        assert f["sample_time_s"] == r["sample_time_s"]
        assert [f[k] for k in ("x", "y", "z", "qx", "qy", "qz", "qw")] == [
            r[k] for k in ("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")]
        with Image.open(output / r["filename"]) as image:
            assert image.size == (320, 240)


def test_tracking_loss_aborts_and_preserves_partial_session(tmp_path):
    output = tmp_path / "orbit"
    result = run_orbit(circle(), output, dropout=10)
    assert result["outcome"] == "aborted"
    assert result["actual_duration_s"] is None
    assert result["saved_views"] == 1
    assert len(rows(output / "flight.csv")) > 1
    captures = rows(output / "capture_metadata.csv")
    assert len(captures) == 60
    assert all(r["accepted"] == "False" and not r["filename"] for r in captures[1:])
    assert (output / "result.json").is_file()


def test_missed_views_not_mislabeled_success(tmp_path):
    result = run_orbit(circle(), tmp_path / "orbit", position_tolerance_m=1e-8)
    assert result["outcome"] == "incomplete"
    assert result["saved_views"] < 60


def test_existing_directory_is_not_overwritten(tmp_path):
    with pytest.raises(FileExistsError):
        run_orbit(circle(), tmp_path)


def test_capture_blocked_during_tracking_recovery(tmp_path, monkeypatch):
    points = [CaptureWaypoint(x, 1, 0, 1, 0, capture) for x, capture in
              ((0, False), (0.05, True), (0.1, False))]

    def fake_simulate(path, *, observer, **kwargs):
        for frame in range(21):
            now = frame / 20
            ref = path.at(now)
            sample = pose(frame, ref.position, math.radians(ref.yaw_deg))
            if frame == 9:
                sample = OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, frame)
            observer(now, ref, sample, RC())
        return Result(0, 0, 0, 0, 0, True)

    monkeypatch.setattr(simulate_orbit, "simulate", fake_simulate)
    output = tmp_path / "orbit"
    result = run_orbit(points, output, speed_m_s=0.1, ramp_seconds=0, window_s=0.05)
    assert result["outcome"] == "incomplete"
    assert result["saved_views"] == 0
    assert rows(output / "capture_metadata.csv")[0]["reason"] == "capture_window_expired"


def test_image_write_failure_is_not_accepted(tmp_path, monkeypatch):
    def fail(*args):
        raise OSError("disk write failed")

    monkeypatch.setattr(simulate_orbit, "_placeholder", fail)
    output = tmp_path / "orbit"
    with pytest.raises(OSError, match="disk write failed"):
        run_orbit(circle(), output)
    result = json.loads((output / "result.json").read_text(encoding="utf-8"))
    assert result["outcome"] == "aborted"
    assert result["saved_views"] == 0
    assert result["error"] == "disk write failed"
    captures = rows(output / "capture_metadata.csv")
    assert len(captures) == 60
    assert all(r["accepted"] == "False" for r in captures)

import csv
import json
from itertools import pairwise
from threading import enumerate as threads

import pytest
import yaml

from drone_capture.trajectory import CaptureWaypoint
from scripts.simulation import acquire_orbit as orbit


def assert_closed(result):
    assert result["land_requested"] and result["workers_stopped"]
    assert not any(t.name.startswith(("orbit-camera", "sim-sdk", "sim-natnet", "capture-writer")) for t in threads())


@pytest.fixture
def short_path(monkeypatch):
    # Exercise the entire lifecycle cheaply. Full paired runs are recorded in MERITVE.
    points = [CaptureWaypoint(1, 0.6, z, -1, -z, True) for z in (0, 0.035, 0.07)]
    monkeypatch.setattr(orbit, "plan_capture_trajectory", lambda **kwargs: points)


@pytest.mark.parametrize(("scenario", "adaptive"), [("healthy", False), ("recover", True)])
def test_end_to_end(tmp_path, monkeypatch, short_path, scenario, adaptive):
    folder = tmp_path / "session"
    stages = []
    run = orbit.reconstruct.run

    def stage(name, args, report, out):
        assert not any(t.name.startswith(("orbit-camera", "sim-", "capture-writer")) for t in threads())
        stages.append(name)
        if name == "sync":
            return run(name, args, report, out)
        assert args.images == folder / "images"
        assert report["sync"]["matched"] == 3
        return {}

    monkeypatch.setattr(orbit.reconstruct, "run", stage)
    result = orbit.acquire(folder, scenario=scenario, adaptive=adaptive, stages=["sparse"])
    assert_closed(result)
    assert result["success"] and result["simulated_landed"]
    assert result["saved"] == result["matched"] == result["planned"] == 3
    assert stages == ["sync", "sparse"]
    assert 0 < result["position_rmse_mm"] <= result["position_max_mm"]
    assert 0 < result["yaw_rmse_deg"] <= result["yaw_max_deg"]
    assert result["coverage_deg"] > 0
    assert (folder / "analysis/trajectory.html").is_file()
    assert len({p.read_bytes() for p in (folder / "images").glob("*.png")}) == 3
    if scenario == "recover":
        assert result["natnet_restarts"] == 1 and result["sdk_attempts"] == 2
        assert len(result["ready_at_s"]) == 3
        with (folder / "control.csv").open() as stream:
            rows = list(csv.DictReader(stream))
        for previous, row in pairwise(rows):
            if row["action"] == "hold" or row["reason"] == "recovered":
                assert row["trajectory_time_s"] == previous["trajectory_time_s"]
                assert row["capture_allowed"] == "False"


@pytest.mark.parametrize(("scenario", "reason"), [
    ("unsafe", "outside_safe_zone"), ("battery", "low_battery"), ("outage", "recovery_timeout"),
    ("no_sdk", "tello_attempts_exhausted"), ("no_tracking", "recovery_timeout"),
])
def test_abort(tmp_path, scenario, reason):
    folder = tmp_path / "session"
    result = orbit.acquire(folder, scenario=scenario, stages=["sparse"])
    assert_closed(result)
    assert result["terminal"] == reason
    assert not result["completed"] and not result["success"]
    assert result["simulated_landed"] == (scenario not in ("outage", "no_sdk"))
    assert not (folder / "reconstruction/sparse").exists()
    if scenario.startswith("no_"):
        assert not result["ready_at_s"] and result["saved"] == 0
    if scenario == "outage":
        assert result["elapsed_s"] == 6.25


@pytest.mark.parametrize("failure", ["camera", "disk", "interrupt"])
def test_failed_capture_or_interruption(tmp_path, monkeypatch, failure):
    folder = tmp_path / "session"

    def fail(*args, **_):
        if failure == "interrupt":
            raise KeyboardInterrupt
        raise OSError("disk")

    if failure == "disk":
        monkeypatch.setattr(orbit.VideoSession, "_capture", fail)
    elif failure == "interrupt":
        monkeypatch.setattr(orbit.Simulation, "advance", fail)
    with pytest.raises({"camera": OSError, "disk": RuntimeError, "interrupt": KeyboardInterrupt}[failure]):
        orbit.acquire(folder, scenario="camera" if failure == "camera" else "healthy")
    result = json.loads((folder / "result.json").read_text())
    assert_closed(result)
    assert not result["success"] and result["simulated_landed"]
    assert not (folder / "reconstruction").exists()


def test_preflight(tmp_path):
    settings = yaml.safe_load((orbit.ROOT / "config.yaml").read_text(encoding="utf-8"))
    config = tmp_path / "test.yaml"
    folder = tmp_path / "new"
    for change in ({"adaptive": 1}, {"speed_m_s": float("nan")}, {"deadline_seconds": 2}, {"live": True}):
        config.write_text(yaml.safe_dump({**settings, "simulation": settings["simulation"] | change}))
        with pytest.raises(ValueError):
            orbit.acquire(folder, config=config)
    with pytest.raises(ValueError):
        orbit.acquire(folder, stages=["dataset"])
    assert not folder.exists()
    with pytest.raises(FileExistsError):
        orbit.acquire(tmp_path)
    with pytest.raises(FileExistsError):
        orbit.main([str(tmp_path), "--compare"])
    assert not (tmp_path / "result.json").exists()


def test_recovery_does_not_extend_deadline(tmp_path, short_path):
    settings = yaml.safe_load((orbit.ROOT / "config.yaml").read_text(encoding="utf-8"))
    settings["simulation"]["deadline_seconds"] = 9
    config = tmp_path / "settings.yaml"
    config.write_text(yaml.safe_dump(settings))
    result = orbit.acquire(tmp_path / "flight", config=config, scenario="recover", adaptive=True)
    assert_closed(result)
    assert result["terminal"] == "flight_deadline"
    assert result["elapsed_s"] == 9
    assert not result["success"]


def test_reconstruction_failure_preserves_acquisition(tmp_path, short_path, monkeypatch):
    folder = tmp_path / "session"

    def fail(*args, **_):
        raise ValueError("No model")

    monkeypatch.setattr(orbit.reconstruct.offline_colmap, "sparse", fail)
    with pytest.raises(ValueError, match="No model"):
        orbit.acquire(folder, stages=["sparse"])
    result = json.loads((folder / "result.json").read_text())
    assert_closed(result)
    assert result["acquired"] and not result["success"]
    assert (folder / "reconstruction/sync/camera.csv").is_file()


def test_sparse_can_use_incomplete_view_set(tmp_path, monkeypatch):
    points = [CaptureWaypoint(1, 0.6, z, -1, -z, True) for z in (0, 0.035, 0.07, 0.105)]
    monkeypatch.setattr(orbit, "plan_capture_trajectory", lambda **kwargs: points)
    capture = orbit.VideoSession._capture

    def stop_after_three(self, *args):
        return len(self.saved) < 3 and capture(self, *args)

    monkeypatch.setattr(orbit.VideoSession, "_capture", stop_after_three)
    monkeypatch.setattr(orbit.reconstruct.offline_colmap, "sparse", lambda *args, **_: {"input": 3})
    result = orbit.acquire(tmp_path / "session", stages=["sparse"])
    assert result["saved"] == 3 and result["planned"] == 4
    assert not result["acquired"] and result["reconstructed"] == ["sparse"]

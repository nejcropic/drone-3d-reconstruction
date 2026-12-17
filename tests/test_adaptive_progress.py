import csv
import math

import pytest

from drone_capture.models import OptiTrackSampleState, OptiTrackSnapshot, RC
from drone_capture.trajectory import CaptureWaypoint, TimedTrajectory
from scripts.simulation.adaptive_progress import AdaptiveProgress
from scripts.simulation.evaluate_tracking import pose
from scripts.simulation.simulate_orbit import run_orbit


def points():
    return [CaptureWaypoint(x, 1, 0, 1, 0, True) for x in (0, 0.05, 0.1)]


def test_progress_freezes_and_restarts_after_three_fresh_poses():
    path = TimedTrajectory(points(), speed_m_s=0.024, yaw_rate_deg_s=5)
    clock = AdaptiveProgress()
    for frame in range(20):
        now = frame / 20
        ref = clock.reference(path, now, pose(frame, path.at(clock.phase).position, 0), RC(), 20)
    assert 0 < clock.phase < path.duration
    assert 0 < clock.scale <= 1
    phase = clock.phase
    clock.reference(path, 1, OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 20), RC(), 20)
    assert clock.phase == phase
    assert clock.scale == 0
    for frame in (21, 22):
        ref = clock.reference(path, frame / 20, pose(frame, path.at(phase).position, 0), RC(), 20)
        assert clock.phase == phase and ref.velocity == (0, 0, 0)
    clock.reference(path, 23 / 20, pose(23, path.at(phase).position, 0), RC(), 20)
    assert clock.scale > 0


def test_adaptive_orbit_exports_monotonic_phase_and_scaled_velocity(tmp_path):
    result = run_orbit(points(), tmp_path / 'orbit', adaptive=True)
    assert result['outcome'] == 'completed'
    assert result['actual_duration_s'] >= result['path_duration_s']
    with (tmp_path / 'orbit' / 'flight.csv').open() as stream:
        rows = list(csv.DictReader(stream))
    phases = [float(r['trajectory_time_s']) for r in rows]
    assert phases == sorted(phases)
    assert phases[-1] == pytest.approx(result['path_duration_s'])
    assert all(0 <= float(r['speed_scale']) <= 1 for r in rows)


def test_adaptive_loss_still_aborts(tmp_path):
    result = run_orbit(points(), tmp_path / 'orbit', adaptive=True, dropout=10)
    assert result['outcome'] == 'aborted'
    assert result['actual_duration_s'] is None


def test_settling_budget_cannot_finish_a_late_reference(tmp_path, monkeypatch):
    def too_slow(self, path, now, snapshot, previous_command, limit):
        if now > 5 * path.duration:
            self.finished_at = now
        return path.at(0)

    monkeypatch.setattr(AdaptiveProgress, "reference", too_slow)
    result = run_orbit(points(), tmp_path / "orbit", adaptive=True, dropout=0)
    assert result["outcome"] == "aborted"
    assert result["elapsed_s"] <= 5 * result["path_duration_s"]
    assert result["actual_duration_s"] is None


def test_saturated_command_reduces_scale():
    path = TimedTrajectory(points(), speed_m_s=0.024, yaw_rate_deg_s=5)
    clock = AdaptiveProgress()
    for frame in range(100):
        ref = clock.reference(path, frame / 20, pose(frame, path.at(clock.phase).position, 0), RC(20), 20)
    assert clock.scale < 0.05
    assert math.hypot(*ref.velocity) < 0.002

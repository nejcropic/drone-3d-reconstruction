import math
from dataclasses import replace

import pytest

from drone_capture.flight.optitrack_hold import _PoseHold, _read_pose
from drone_capture.models import RC
from drone_capture.trajectory import CaptureWaypoint, MotionReference, TimedTrajectory
from examples.drone.simulate_trajectory_segment import advance, pose
from scripts.simulation.evaluate_tracking import simulate


def waypoint(x, yaw=0, y=1):
    return CaptureWaypoint(x, y, 0, math.cos(math.radians(yaw)), -math.sin(math.radians(yaw)), True)


def test_tilted_body_uses_projected_nose_and_ignores_quaternion_sign():
    sample = pose(0, (0, 0, 0), 0)
    # Rz(30) Rx(60) rotates +X towards +Y without changing heading.
    a, b = math.radians(15), math.radians(30)
    for factor in (2, -1):
        m = replace(sample.measurement, qx=factor * math.cos(a) * math.sin(b),
                    qy=factor * math.sin(a) * math.sin(b), qz=factor * math.sin(a) * math.cos(b),
                    qw=factor * math.cos(a) * math.cos(b))
        assert _read_pose(replace(sample, measurement=m), 0).yaw == pytest.approx(0)
    vertical = replace(sample.measurement, qz=1, qw=1)
    assert _read_pose(replace(sample, measurement=vertical), 0) is None


@pytest.mark.parametrize("heading", [0, 45, 90, 180, -90, -135])
def test_saturation_preserves_world_direction(heading):
    yaw = math.radians(heading)
    sample = pose(0, (0, 0, 0), yaw)
    command = _PoseHold(sample, target_position=(1, 0, 0.6)).step(sample, now=0)
    x, _, z = advance((0, 0, 0), yaw, command)
    assert math.atan2(z, x) == pytest.approx(math.atan2(0.6, 1), abs=0.04)
    assert max(map(abs, command.channels)) == 20


def test_yaw_and_translation_synchronize_and_stop_across_wrap():
    path = TimedTrajectory([waypoint(0, 179), waypoint(0, 179), waypoint(1, -179)],
                           speed_m_s=2, yaw_rate_deg_s=1, ramp_seconds=1)
    assert path.duration == pytest.approx(3)
    assert path.at(0).velocity == (0, 0, 0)
    assert path.at(1.5).yaw_deg == pytest.approx(180)
    assert path.at(1.5).position == pytest.approx((0.5, 1, 0))
    assert path.at(1.5).velocity == pytest.approx((0.5, 0, 0))
    assert path.at(3.1) == MotionReference((1, 1, 0), -179)


@pytest.mark.parametrize("speed", [0, -1, math.nan, math.inf])
def test_plan_rejects_bad_speeds(speed):
    with pytest.raises(ValueError):
        TimedTrajectory([waypoint(0), waypoint(1)], speed_m_s=speed, yaw_rate_deg_s=5)


def test_bad_reference_never_generates_saturated_commands():
    with pytest.raises(ValueError):
        MotionReference((math.nan, 0, 0), 0)
    with pytest.raises(ValueError):
        TimedTrajectory([waypoint(0), replace(waypoint(1), look_x=0)], speed_m_s=1, yaw_rate_deg_s=1)


def test_motion_feedforward_is_gated_by_tracking():
    sample = pose(0, (0, 1, 0), 0)
    hold = _PoseHold(sample)
    target = MotionReference((0, 1, 0), 0, (0.01, 0.01, 0), 3)
    moving = hold.step(sample, now=0, reference=target)
    assert moving.fb > 0 and moving.ud > 0 and moving.yaw < 0
    assert hold.step(sample, now=0.1, reference=target) == RC()
    with pytest.raises(TimeoutError):
        hold.step(sample, now=0.3, reference=target)


def test_feedback_with_delay_gust_noise_and_short_outage():
    path = TimedTrajectory([waypoint(0), waypoint(0.1, 12, 1.05)], speed_m_s=0.024,
                           yaw_rate_deg_s=5, ramp_seconds=1)
    baseline = simulate(path, feedforward=False)
    improved = simulate(path, feedforward=True)
    assert improved.rmse_mm < baseline.rmse_mm / 2
    assert improved.yaw_rmse_deg < baseline.yaw_rmse_deg / 2
    assert improved.completed and improved.peak_mm < 20 and improved.overshoot_mm < 10
    with pytest.raises(TimeoutError):
        simulate(path, feedforward=True, dropout=6)


@pytest.mark.parametrize(("gain", "yaw_gain", "lag"), [
    (0.5, 0.7, 5), (4.16, 1.7, 5), (4.16, 1.7, 8), (6, 2, 6),
])
def test_delayed_gain_mismatch_settles_after_horizontal_stop(gain, yaw_gain, lag):
    path = TimedTrajectory([waypoint(0), waypoint(0.1, math.degrees(0.25), 1.04), waypoint(0.1)],
                           speed_m_s=0.024, yaw_rate_deg_s=5, ramp_seconds=1)
    for seed in range(5):
        result = simulate(path, feedforward=True, seed=seed, horizontal_gain=gain,
                          yaw_gain=yaw_gain, delay_ticks=lag)
        assert result.completed
        assert result.tail_peak_mm < 15
        assert result.peak_mm < 60

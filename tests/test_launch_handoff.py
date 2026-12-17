from types import SimpleNamespace

import pytest

from drone_capture.flight.horizontal_hold_math import LAND_DRIFT_ACCEL_M_S2, land_travel_s
from drone_capture.flight.launch_handoff import LaunchHandoff


def pose(xyz, frame, stamp, *, body=15, stream=1, yaw=0.):
    return SimpleNamespace(position=xyz, frame=frame, received=stamp, body=body, stream=stream, yaw=yaw)


def snapshot(p, *, valid=True):
    m = SimpleNamespace(position_m=p.position, frame_number=p.frame, received_monotonic_seconds=p.received,
                        rigid_body_id=p.body, session_generation=p.stream, tracking_valid=valid,
                        reported_tracking_valid=valid)
    return SimpleNamespace(measurement=m, state="valid" if valid else "tracking_invalid")


def setup_handoff(yaw=0.):
    ground = pose((1., 0.9, 2.), 1, 0., yaw=yaw)
    h = LaunchHandoff(ground, height_m=0.8)
    for i in range(31):
        t = 1.75 + i / 120
        p = pose((1.25 + 0.1 * (t - 2), 1.7, 2.), 200+i, t, yaw=yaw)
        h.observe(snapshot(p))
    return h, p


@pytest.mark.parametrize("yaw,expected", [(0., (0,-4)), (90., (-4,0)), (-90., (4,0)), (180., (0,4))])
def test_first_command_uses_launch_reference_and_actual_velocity(yaw, expected):
    h, p = setup_handoff(yaw)
    state, velocity = h.prepare(p, 2.01)
    assert state.reference_xyz_m == pytest.approx((1., 1.7, 2.))
    assert state.relative_height_m == pytest.approx(0.8)
    assert state.velocity_xyz_m_s == pytest.approx((0.1, 0., 0.))
    assert state.first_lr_fb == expected
    assert velocity.update((1.255, 2.), 2.05) == pytest.approx((0.1, 0.))


@pytest.mark.parametrize("xyz", [(1.51, 1.7, 2.), (1.25, 1.2, 2.), (1.25, 2.41, 2.)])
def test_existing_volume_not_relaxed(xyz):
    h, p = setup_handoff()
    p.position = xyz
    with pytest.raises(RuntimeError, match="boundary"):
        h.prepare(p, 2.01)


def test_stale_and_future_anchor():
    h, p = setup_handoff()
    for now in (2.09, 1.99):
        with pytest.raises(RuntimeError, match="Stale"):
            h.prepare(p, now)


def test_stream_change_does_not_resume_handoff():
    h, p = setup_handoff()
    h.observe(snapshot(pose(p.position, 231, 2.01, stream=2)))
    h.observe(snapshot(pose(p.position, 232, 2.02)))
    with pytest.raises(RuntimeError, match="coherent"):
        h.prepare(pose(p.position, 232, 2.02), 2.03)


def test_missing_sample_or_history_ahead_is_not_used():
    h, p = setup_handoff()
    h.observe(snapshot(pose(p.position, 231, 2.01)))
    with pytest.raises(RuntimeError, match="coherent"):
        h.prepare(p, 2.02)
    h.observe(SimpleNamespace(measurement=None, state="no_data"))
    with pytest.raises(RuntimeError, match="coherent"):
        h.prepare(p, 2.02)


def test_recent_history_may_precede_anchor():
    h, p = setup_handoff()
    state, v = h.prepare(pose((1.252, 1.7, 2.), 232, 2.02), 2.03)
    assert state.velocity_xyz_m_s[0] == pytest.approx(0.1)
    assert v.stamp == pytest.approx(2.02)


def test_queued_ground_history_does_not_seed_control():
    h, p = setup_handoff()
    h.begin_takeoff(2.01)
    h.observe(snapshot(p))
    with pytest.raises(RuntimeError, match="No valid persisted"):
        h.prepare_control(lambda: 2.02, lambda *_: p)


def test_excursion_between_takeoff_checks_latches_without_stopping_recorder():
    h, p = setup_handoff()
    h.begin_takeoff(2.)
    h.observe(snapshot(pose((1.51, 1.7, 2.), 231, 2.01)))
    h.observe(snapshot(pose(p.position, 232, 2.02)))
    with pytest.raises(RuntimeError, match="boundary"):
        h.check_path()


def test_projected_offset_extrapolates_land_travel():
    h, p = setup_handoff()
    # Offset 0.25 m at the newest pose, LAND travel from 0.8 m at 0.1 m/s, drift margin.
    t = land_travel_s(0.8)
    assert h.projected_offset(p.received) == pytest.approx(0.25 + 0.1 * t + 0.5 * LAND_DRIFT_ACCEL_M_S2 * t * t)
    assert h.projected_offset(p.received + 0.2) is None  # stale history
    h.observe(snapshot(pose((1.26, 1.7, 2.), 300, p.received + 0.01), valid=False))
    assert h.projected_offset(p.received + 0.01) is None  # tracking interruption resets history

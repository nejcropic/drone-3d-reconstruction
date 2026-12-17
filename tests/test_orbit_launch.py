import math

import pytest

from drone_capture.flight.optitrack_hold import _PoseHold, _read_pose
from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot, RC
from drone_capture.trajectory import MotionReference
from drone_capture.flight.orbit_launch import OrbitTakeoffHistory


RESPONSE = ((0., .005), (.005, 0.))


def snapshot(frame, stamp, xyz, *, valid=True, session=1, body=15):
    m = OptiTrackMeasurement(body, frame, *xyz, 0., 0., 0., 1., valid, valid, stamp, stamp, session)
    return OptiTrackSnapshot(OptiTrackSampleState.VALID if valid else OptiTrackSampleState.TRACKING_INVALID,
                            m, 0., frame)


def volume(xyz, *, ascending=False):
    x, y, z = xyz
    if not (-.5 < x < .5 and -.5 < z < .5 and (.88 if ascending else 1.25) < y < 2.4):
        raise RuntimeError("Fixture volume boundary")


def history():
    ground = _read_pose(snapshot(1, 0., (0., .9, 0.)), 0.)
    h = OrbitTakeoffHistory(ground, started_at=0., nose_axis="+X",
                            validate_ascent=lambda xyz: volume(xyz, ascending=True), validate_airborne=volume)
    # Smooth ascent, then outward motion at 10 cm/s over the last 250 ms.
    for i in range(1, 121):
        t = i / 120
        p = snapshot(i+1, t, (.25*t if t < .7 else .175 + .1*(t-.7), .9 + .8*min(t/.7, 1.), 0.))
        h.observe(p, t)
    return h, p


def test_handoff_holds_the_measured_airborne_pose_with_seeded_velocity():
    h, p = history()
    state, controller = h.prepare(p, 1., horizontal_response=RESPONSE, rc_limit=4)
    # The reference is where the aircraft is, not the launch point it drifted from.
    assert state.reference.position == pytest.approx((.205, 1.7, 0.))
    assert state.relative_height_m == pytest.approx(.8)
    assert state.velocity_xyz_m_s == pytest.approx((.1, 0., 0.))
    # Zero position error: only the seeded velocity damping acts, so the first command is small.
    first = controller.step(p, now=1., reference=state.reference)
    assert first == RC(fb=-1)
    # A moving reference can begin at the stationary reference without rebuilding the controller.
    assert controller.step(p, now=1., reference=MotionReference(state.reference.position, state.reference.yaw_deg)) == first
    p2 = snapshot(122, 1.05, (.21, 1.7, 0.))
    controller.step(p2, now=1.05, reference=MotionReference((.206, 1.7, 0.), 0., (.02, 0., 0.)))
    assert controller._velocity[0] == pytest.approx(.1)


def test_seed_changes_damping_at_zero_position_error():
    p = snapshot(1, 1., (0., 1.7, 0.))
    cold = _PoseHold(p, horizontal_response=RESPONSE, rc_limit=4)
    warm = _PoseHold(p, horizontal_response=RESPONSE, rc_limit=4, initial_velocity_xyz_m_s=(.2, 0., 0.))
    assert cold.step(p, now=1.) == RC()
    assert warm.step(p, now=1.) == RC(fb=-2)
    assert warm.step(snapshot(2, 1.01, (0., 1.7, 0.), valid=False), now=1.01) == RC()
    assert warm.recovering


@pytest.mark.parametrize("velocity", [(0., 0.), (0., math.nan, 0.), (0., 0., math.inf)])
def test_invalid_seed(velocity):
    with pytest.raises(ValueError, match="initial XYZ"):
        _PoseHold(snapshot(1, 1., (0., 1.7, 0.)), initial_velocity_xyz_m_s=velocity)


@pytest.mark.parametrize("fault", ["invalid", "identity", "regression", "jump", "boundary", "stale"])
def test_fault_latched(fault):
    h, p = history()
    frame, stamp, xyz = 122, 1.01, (.206, 1.7, 0.)
    if fault == "regression":
        frame = 100
    if fault == "jump":
        xyz = (.4, 1.7, .4)
    if fault == "boundary":
        xyz = (.205, 2.41, 0.)
        # Set the last valid pose close enough to test the geometry check itself.
        from dataclasses import replace
        h.previous = replace(h.previous, position=(.205, 2.35, 0.))
    bad = snapshot(frame, stamp, xyz, valid=fault != "invalid", session=2 if fault == "identity" else 1)
    with pytest.raises(RuntimeError):
        h.observe(bad, 1.2 if fault == "stale" else stamp)
    with pytest.raises(RuntimeError):
        h.prepare(p, 1., horizontal_response=RESPONSE, rc_limit=4)


def test_insufficient_ascent_history_cannot_initialize():
    ground = _read_pose(snapshot(1, 0., (0., .9, 0.)), 0.)
    h = OrbitTakeoffHistory(ground, started_at=0., nose_axis="+X",
                            validate_ascent=lambda _: None, validate_airborne=lambda _: None)
    p = snapshot(2, .01, (0., 1., 0.))
    with pytest.raises(RuntimeError, match="No coherent"):
        h.prepare(p, .01, horizontal_response=RESPONSE, rc_limit=4)


def startup(check_landing=lambda p, v: None):
    from drone_capture.trajectory import CaptureWaypoint, TimedTrajectory
    from drone_capture.flight.orbit_launch import OrbitStartup

    h, p = history()
    state, _ = h.prepare(p, 1., horizontal_response=RESPONSE, rc_limit=10)
    x, y, z = state.reference.position
    route = TimedTrajectory([CaptureWaypoint(x, y, z, 1., 0., False), CaptureWaypoint(x + .3, y, z, 1., 0., False)],
                            speed_m_s=.03, yaw_rate_deg_s=3., ramp_seconds=1.)
    return state, OrbitStartup(state, None, route, now=1., check_landing=check_landing)


def test_startup_holds_until_settled_then_starts_route_at_handoff_pose():
    from drone_capture.flight.orbit_launch import SETTLED_FOR_S, STABILIZE_MIN_S

    state, s = startup()
    ref = state.reference
    assert s.reference_at(0.).position == pytest.approx(ref.position)
    assert s.phase_name(0.) == "stabilize" and s.duration == pytest.approx(s.orbit.duration)
    moving = (ref.position[0] + .05, ref.position[1], ref.position[2])
    assert not s.stabilize(moving, 0., (.06, 0., 0.), 1.5)  # too fast
    assert not s.stabilize(moving, 0., (.0, 0., 0.), 1. + STABILIZE_MIN_S - .5)
    assert not s.stabilize(moving, 0., (.0, 0., 0.), 1. + STABILIZE_MIN_S)  # settled only .5 s
    assert s.stabilize(moving, 0., (.0, 0., 0.), 1. + STABILIZE_MIN_S - .5 + SETTLED_FOR_S)
    assert s.phase_name(0.) == "orbit"


@pytest.mark.parametrize("case", ["timeout", "height", "yaw", "landing"])
def test_startup_aborts_when_it_cannot_settle(case):
    from drone_capture.flight.orbit_launch import STABILIZE_TIMEOUT_S

    def landing(position, velocity):
        if case == "landing" and velocity[0] > .15:
            raise RuntimeError("projected_touchdown")

    state, s = startup(landing)
    x, y, z = state.reference.position
    position, yaw, now = (x + .15, y, z), 0., 2.
    if case == "timeout":
        now = 1. + STABILIZE_TIMEOUT_S
    if case == "height":
        position = (x, y - .21, z)
    if case == "yaw":
        yaw = 16.
    with pytest.raises(RuntimeError, match={"timeout": "launch_not_stabilized", "height": "Altitude",
                                            "yaw": "Yaw", "landing": "projected"}[case]):
        s.stabilize(position, yaw, (.2 if case == "landing" else 0., 0., 0.), now)
    assert not s.stabilized

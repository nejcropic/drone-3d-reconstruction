import math

import pytest

from drone_capture._optitrack_hold import _PoseHold, _read_pose
from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot, RC
from drone_capture.trajectory import MotionReference
from scripts.orbit_launch import OrbitTakeoffHistory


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


def test_warm_controller_retains_velocity_through_reference_change():
    h, p = history()
    state, controller = h.prepare(p, 1., horizontal_response=RESPONSE, rc_limit=4)
    assert state.reference.position == pytest.approx((0., 1.7, 0.))
    assert state.relative_height_m == pytest.approx(.8)
    assert state.velocity_xyz_m_s == pytest.approx((.1, 0., 0.))
    first = controller.step(p, now=1., reference=state.reference)
    assert first == RC(fb=-4)
    # A moving reference can begin at the stationary reference without rebuilding the controller.
    assert controller.step(p, now=1., reference=MotionReference(state.reference.position, state.reference.yaw_deg)) == first
    p2 = snapshot(122, 1.05, (.21, 1.7, 0.))
    controller.step(p2, now=1.05, reference=MotionReference((.001, 1.7, 0.), 0., (.02, 0., 0.)))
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


def test_startup_pd_and_blend_preserve_reference_and_limits():
    from dataclasses import replace
    from scripts.orbit_launch import OrbitStartup, BLEND_S, HOLD_S
    from drone_capture.trajectory import CaptureWaypoint, TimedTrajectory

    h, p = history()
    state, controller = h.prepare(p, 1., horizontal_response=RESPONSE, rc_limit=10)
    # 10 cm/s at 0.205 m would already project past 0.5 m from the 0.8 m hover height.
    v = (.05, 0., 0.)
    state = replace(state, velocity_xyz_m_s=v)
    pose = _read_pose(p, 1.)
    route = TimedTrajectory([CaptureWaypoint(0., 1.7, 0., 1., 0., False),
                             CaptureWaypoint(.3, 1.7, 0., 1., 0., False)],
                            speed_m_s=.03, yaw_rate_deg_s=3., ramp_seconds=1.)
    startup = OrbitStartup(state, h.ground, None, route, center=(-1., 0.), clearance=.3)
    assert startup.reference_at(0.) == startup.reference_at(HOLD_S) == state.reference
    assert startup.reference_at(HOLD_S + 1e-8).position == pytest.approx(state.reference.position)
    full = controller.step(p, now=1., reference=state.reference)
    assert startup.command(full, pose, v, 0.) == RC(fb=-4)
    assert startup.command(RC(10, -10, 10, 10), pose, v, HOLD_S) == RC(fb=-4)
    assert startup.command(RC(10, -10, 10, 10), pose, v, HOLD_S+.5) == RC(5,-7,5,5)
    assert startup.command(full, pose, v, HOLD_S+BLEND_S) == full
    assert startup.phase_name(0.) == 'stabilize' and startup.phase_name(HOLD_S) == 'orbit'
    assert startup.duration == pytest.approx(HOLD_S + route.duration)


@pytest.mark.parametrize('pos,ref,blocked', [((1.,1.,0.), (-1.,1.,0.), True),
    ((1.,1.,0.), (2.,1.,0.), False), ((1.,1.,.3), (-1.,1.,.3), True),
    ((1.,1.,.31), (-1.,1.,.31), False), ((1.,1.,0.), (1.,1.,0.), False)])
def test_return_segment(pos, ref, blocked):
    from scripts.orbit_launch import check_return_segment
    if blocked:
        with pytest.raises(RuntimeError, match='object clearance'):
            check_return_segment(pos, ref, (0.,0.), .3)
    else:
        check_return_segment(pos, ref, (0.,0.), .3)


def test_startup_projected_boundary():
    from dataclasses import replace
    from types import SimpleNamespace
    from scripts.orbit_launch import OrbitStartup
    h, p = history()
    state, _ = h.prepare(p, 1., horizontal_response=RESPONSE, rc_limit=10)
    with pytest.raises(RuntimeError, match='Projected drift'):
        OrbitStartup(replace(state, airborne_xyz_m=(.46, 1.7, 0.), velocity_xyz_m_s=(.1,0.,0.)),
                     h.ground, None, SimpleNamespace(duration=20.), center=(-1.,0.), clearance=.3)

import math

from drone_capture.models import OptiTrackMeasurement, OptiTrackSnapshot, OptiTrackSampleState, RC
from drone_capture.trajectory import CaptureWaypoint, TimedTrajectory
from scripts.simulation.connection_recovery import Action
from scripts.simulation.recovery_tracking import RecoveryTracking


def tracker(deadline=10):
    path = TimedTrajectory([CaptureWaypoint(0, 1, 0, 1, 0, True),
                            CaptureWaypoint(.1, 1, 0, 1, 0, True)],
                           speed_m_s=.024, yaw_rate_deg_s=5, ramp_seconds=.5)
    return RecoveryTracking(path, flight_deadline=deadline,
                            in_safe_zone=lambda pose: math.dist(pose.position, (0, 1, 0)) <= .2)


def pose(now, frame, *, x=0, session=0, valid=True, reported=True):
    m = OptiTrackMeasurement(15, frame, x, 1., 0., 0., 0., 0., 1.,
                             valid, reported, now, now, session)
    return OptiTrackSnapshot(OptiTrackSampleState.VALID if valid else OptiTrackSampleState.TRACKING_INVALID,
                             m, 0., frame)


def tick(control, now, frame, *, snapshot=None, **kwargs):
    status = snapshot if snapshot is not None else pose(now, frame, x=control._path.at(control.phase).position[0])
    args = dict(tello_ready=True, resume_ready=True)
    args.update(kwargs)
    return control.step(status, now=now, **args)


def test_pose_loss_freezes_reference_and_capture_then_resets_regulator():
    c = tracker()
    for i in range(20):
        r = tick(c, i*.05, i)
    phase = r.trajectory_time_s
    old_controller = c._controller
    for i in range(20, 60):
        r = tick(c, i*.05, i, snapshot=pose(i*.05, i, valid=False))
        assert r.decision.action == Action.HOLD and r.command == RC()
        assert not r.capture_allowed and r.trajectory_time_s == phase
    for i in (60, 61):
        r = tick(c, i*.05, i)
        assert r.decision.action == Action.HOLD
    r = tick(c, 62*.05, 62)
    assert r.decision.reason == 'recovered' and not r.capture_allowed
    assert r.trajectory_time_s == phase and r.reference.velocity == (0., 0., 0.)
    assert c._controller is not old_controller
    r = tick(c, 63*.05, 63)
    assert r.capture_allowed and r.trajectory_time_s > phase
    assert max(map(abs, r.command.channels)) <= 10
    assert 0 < r.reference.velocity[0] < .024


def test_tello_loss_does_not_send_motion_or_capture_until_ready():
    c = tracker()
    tick(c, 0, 0)
    r = tick(c, .05, 1, tello_ready=False)
    assert r.command is None and r.decision.reconnect_tello and not r.capture_allowed
    for i in range(2, 6):
        r = tick(c, i*.05, i, tello_ready=True, resume_ready=False)
        assert r.decision.action == Action.HOLD and r.command == RC()
    for i in (6, 7, 8):
        r = tick(c, i*.05, i)
    assert r.decision.reason == 'recovered' and r.trajectory_time_s == 0


def test_out_of_zone_after_reconnect_is_terminal():
    c = tracker()
    tick(c, 0, 0)
    tick(c, .05, 1, tello_ready=False)
    r = tick(c, .1, 2, snapshot=pose(.1, 2, x=.31))
    assert r.decision.reason == 'outside_safe_zone' and r.command is None
    assert tick(c, .15, 3).decision.action == Action.ABORT


def test_recovery_timeout_does_not_resume():
    c = tracker()
    tick(c, 0, 0)
    for i in range(1, 102):
        r = tick(c, i*.05, i, snapshot=pose(i*.05, i, valid=False))
    assert r.decision.reason == 'recovery_timeout'
    assert tick(c, 5.2, 102).decision.action == Action.ABORT


def test_scheduler_gap_requires_recovery():
    c = tracker()
    tick(c, 0, 0)
    r = tick(c, 1, 1)
    assert r.decision.action == Action.HOLD and r.trajectory_time_s == 0


def test_reported_tracking_invalid_is_not_accepted():
    c = tracker()
    tick(c, 0, 0)
    r = tick(c, .05, 1, snapshot=pose(.05, 1, reported=False))
    assert r.decision.action == Action.HOLD


def test_reconnect_new_session_restarts_only_after_three_frames():
    c = tracker()
    tick(c, 0, 0)
    for i in range(1, 4):
        r = tick(c, .05*i, i, snapshot=pose(.05*i, i, session=1))
    assert r.decision.reason == 'recovered'
    assert r.trajectory_time_s == 0


def test_absolute_deadline_has_priority_over_recovery():
    c = tracker(deadline=.2)
    tick(c, 0, 0)
    tick(c, .05, 1, tello_ready=False)
    assert tick(c, .2, 2).decision.reason == 'flight_deadline'


def test_changed_pose_with_repeated_frame_freezes_progress():
    c = tracker()
    tick(c, 0, 0)
    r = tick(c, .05, 0, snapshot=pose(.05, 0, x=.001))
    assert r.decision.action == Action.HOLD and not r.capture_allowed


def test_outside_zone_not_masked_by_unordered_frame():
    c = tracker()
    tick(c, 0, 1)
    r = tick(c, .05, 0, snapshot=pose(.05, 0, x=.31))
    assert r.decision.action == Action.ABORT


def test_same_cached_snapshot_does_not_authorize_capture_or_progress():
    c = tracker()
    sample = pose(0, 0)
    tick(c, 0, 0, snapshot=sample)
    r = tick(c, .05, 0, snapshot=sample)
    assert r.decision.action == Action.HOLD
    assert not r.capture_allowed and r.trajectory_time_s == 0

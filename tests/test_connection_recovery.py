import pytest

from scripts.simulation.connection_recovery import Action, RecoveryPolicy


def step(policy, now, frame=1, **overrides):
    inputs = dict(pose_key=(15, 0, frame), in_zone=True, tello_ready=True, resume_ready=True)
    inputs.update(overrides)
    return policy.step(now, **inputs)


def test_optitrack_loss_holds_then_resumes_after_three_new_frames():
    p = RecoveryPolicy(flight_deadline=20)
    assert step(p, 0).action == Action.RUN
    d = step(p, .1, pose_key=None, in_zone=None)
    assert d.action == Action.HOLD and d.neutral_rc and not d.reconnect_optitrack
    for now, frame in [(2., 2), (2.05, 2), (2.1, 3)]:
        assert step(p, now, frame).action == Action.HOLD
    assert step(p, 2.15, 4).reason == 'recovered'


def test_transport_reconnect_once_and_exact_timeout_latches():
    p = RecoveryPolicy(flight_deadline=20)
    d = step(p, 0, pose_key=None, in_zone=None, optitrack_transport_lost=True)
    assert d.reconnect_optitrack
    assert not step(p, 4.99, pose_key=None, in_zone=None, optitrack_transport_lost=True).reconnect_optitrack
    assert step(p, 5).reason == 'recovery_timeout'
    assert step(p, 5.1, 2).action == Action.ABORT


def test_flight_deadline_not_extended():
    p = RecoveryPolicy(flight_deadline=2)
    assert step(p, 1, pose_key=None).action == Action.HOLD
    assert step(p, 2).reason == 'flight_deadline'


def test_tello_attempts_are_bounded_and_no_neutral_when_disconnected():
    p = RecoveryPolicy(flight_deadline=20)
    for t in (0., .5, 1.):
        d = step(p, t, tello_ready=False)
        assert d.reconnect_tello and not d.neutral_rc
    assert step(p, 1.5, tello_ready=False).reason == 'tello_attempts_exhausted'


def test_busy_attempt_not_repeated_and_cannot_resume():
    p = RecoveryPolicy(flight_deadline=20)
    assert step(p, 0, tello_ready=False).reconnect_tello
    for t in (.5, 1., 1.5):
        d = step(p, t, tello_ready=True, tello_attempt_busy=True)
        assert d.action == Action.HOLD and not d.reconnect_tello
    for i in range(3):
        d = step(p, 2+i*.05, i+2)
    assert d.reason == 'recovered'


def test_link_recovery_without_verified_airborne_state_holds():
    p = RecoveryPolicy(flight_deadline=20)
    step(p, 0, tello_ready=False)
    for i in range(1, 10):
        assert step(p, i*.1, i, resume_ready=False).action == Action.HOLD
    assert step(p, 5).action == Action.ABORT


def test_outside_zone_aborts_even_during_link_loss():
    p = RecoveryPolicy(flight_deadline=20)
    d = step(p, 0, tello_ready=False, in_zone=False)
    assert d.action == Action.ABORT and d.reason == 'outside_safe_zone'
    assert not d.reconnect_tello
    assert step(p, .1).action == Action.ABORT


def test_both_links_lost_then_pose_unknown_prevents_resume():
    p = RecoveryPolicy(flight_deadline=20)
    d = step(p, 0, pose_key=None, in_zone=None, tello_ready=False, optitrack_transport_lost=True)
    assert d.reconnect_tello and d.reconnect_optitrack and not d.neutral_rc
    for i in range(1, 4):
        assert step(p, i*.1, pose_key=None, in_zone=None).action == Action.HOLD
    assert step(p, 5, pose_key=None, in_zone=None).action == Action.ABORT


def test_reconnect_new_session_requires_three_distinct_frames():
    p = RecoveryPolicy(flight_deadline=20)
    step(p, 0)
    for i in range(3):
        d = step(p, .1+i*.05, pose_key=(15, 1, i))
    assert d.reason == 'recovered'


def test_new_rigid_body_is_not_accepted():
    p = RecoveryPolicy(flight_deadline=20)
    step(p, 0)
    assert step(p, .1, pose_key=(16, 1, 1)).reason == 'rigid_body_changed'


def test_old_frame_does_not_resume():
    p = RecoveryPolicy(flight_deadline=20)
    step(p, 0, 10)
    for i in range(3):
        assert step(p, .1+i*.05, i+1).action == Action.HOLD


@pytest.mark.parametrize('kwargs', [{'timeout': 6}, {'max_attempts': 4}, {'retry_interval': 0}])
def test_invalid_bounds(kwargs):
    with pytest.raises(ValueError):
        RecoveryPolicy(flight_deadline=20, **kwargs)


def test_previous_frame_not_counted_as_recovery():
    p = RecoveryPolicy(flight_deadline=20)
    step(p, 0, 10)
    step(p, .05, pose_key=None)
    assert step(p, .1, 10).action == Action.HOLD
    assert step(p, .15, 11).action == Action.HOLD
    assert step(p, .2, 12).action == Action.HOLD
    assert step(p, .25, 13).reason == 'recovered'


def test_active_reconnect_prevents_motion_even_with_healthy_inputs():
    p = RecoveryPolicy(flight_deadline=20)
    d = step(p, 0, tello_attempt_busy=True)
    assert d.action == Action.HOLD and not d.neutral_rc


def test_recovery_cannot_replay_frames_seen_before_link_ready():
    policy = RecoveryPolicy(flight_deadline=20)
    step(policy, 0, 1)
    step(policy, .05, 10, tello_ready=False)
    for i, frame in enumerate((8, 9, 10, 11, 12)):
        assert step(policy, .1 + i*.05, frame).action == Action.HOLD
    assert step(policy, .35, 13).reason == "recovered"


def test_session_rollback_and_unverified_zone_cannot_resume():
    policy = RecoveryPolicy(flight_deadline=20)
    step(policy, 0, 1)
    step(policy, .05, pose_key=(15, 1, 1))
    for frame in (2, 3, 4):
        assert step(policy, frame*.05, frame).action == Action.HOLD
    assert step(policy, .25, pose_key=None, in_zone=False).action == Action.ABORT

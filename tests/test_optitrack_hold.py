import math

import pytest

from drone_capture.models import (
    OptiTrackMeasurement,
    OptiTrackSampleState,
    OptiTrackSnapshot,
    RC,
)
from drone_capture.flight.optitrack_hold import _PoseHold


def pose(*, x=0.0, y=0.0, z=0.0, yaw=0.0, frame=1, received=0.0,
         generation=1, rigid_body=15, tracking_valid=True):
    half_yaw = yaw / 2
    measurement = OptiTrackMeasurement(
        rigid_body_id=rigid_body,
        frame_number=frame,
        x_m=x,
        y_m=y,
        z_m=z,
        qx=0.0,
        qy=math.sin(half_yaw),
        qz=0.0,
        qw=math.cos(half_yaw),
        tracking_valid=tracking_valid,
        reported_tracking_valid=tracking_valid,
        source_timestamp_seconds=received,
        received_monotonic_seconds=received,
        session_generation=generation,
    )
    state = (OptiTrackSampleState.VALID if tracking_valid
             else OptiTrackSampleState.TRACKING_INVALID)
    return OptiTrackSnapshot(state, measurement, 0.0, generation)


def no_data(generation=1):
    return OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, generation)


def stale(snapshot):
    return OptiTrackSnapshot(OptiTrackSampleState.STALE,
                             snapshot.measurement, 1.0, snapshot.generation)


def test_reference_pose_commands_zero():
    reference = pose()
    hold = _PoseHold(reference)

    assert hold.step(reference, now=0.0) == RC()


@pytest.mark.parametrize(
    ("offset", "channel"),
    [
        ({"x": 0.1}, "fb"),
        ({"y": 0.1}, "ud"),
    ],
)
def test_position_error_uses_jans_world_mapping(offset, channel):
    reference = pose()
    hold = _PoseHold(reference)

    command = hold.step(pose(**offset, frame=2, received=0.01), now=0.01)

    assert getattr(command, channel) < 0


def test_yaw_error_uses_shortest_angle_across_wrap():
    reference = pose(yaw=math.radians(179))
    hold = _PoseHold(reference)

    command = hold.step(
        pose(yaw=math.radians(-179), frame=2, received=0.01), now=0.01
    )

    assert command.yaw > 0


def test_commands_are_clamped_to_configured_limit():
    reference = pose()
    hold = _PoseHold(reference, rc_limit=7)

    command = hold.step(pose(x=0.1, frame=2, received=0.01), now=0.01)

    assert command.fb == -7
    assert all(-7 <= channel <= 7 for channel in command.channels)


@pytest.mark.parametrize("outage", [no_data(), stale(pose()), pose(tracking_valid=False)])
def test_outage_returns_neutral_immediately(outage):
    hold = _PoseHold(pose())

    assert hold.step(outage, now=0.01) == RC()


def test_stream_generation_reset_returns_neutral_and_starts_recovery():
    hold = _PoseHold(pose())

    reset_frame = pose(x=0.1, frame=2, received=0.01, generation=2)
    assert hold.step(reset_frame, now=0.01) == RC()
    assert hold.step(pose(x=0.1, frame=3, received=0.02, generation=2), now=0.02) == RC()
    command = hold.step(pose(x=0.1, frame=4, received=0.03, generation=2), now=0.03)

    assert command.fb < 0


def test_recovery_requires_newer_timestamp_after_stream_reset():
    hold = _PoseHold(pose())
    assert hold.step(pose(frame=2, received=0.02), now=0.02) == RC()

    # A new stream's first frame can reuse an old timestamp; it cannot count.
    assert hold.step(pose(x=0.1, frame=1, received=0.02, generation=2), now=0.03) == RC()
    assert hold.step(pose(x=0.1, frame=2, received=0.04, generation=2), now=0.04) == RC()
    assert hold.step(pose(x=0.1, frame=3, received=0.05, generation=2), now=0.05) == RC()
    command = hold.step(pose(x=0.1, frame=4, received=0.06, generation=2), now=0.06)

    assert command.fb < 0


def test_world_displacement_correction_rotates_with_target_yaw():
    at_zero_yaw = _PoseHold(pose())
    zero_yaw_command = at_zero_yaw.step(
        pose(x=0.03, frame=2, received=0.01), now=0.01
    )
    at_ninety_yaw = _PoseHold(pose(yaw=math.pi / 2))
    ninety_yaw_command = at_ninety_yaw.step(
        pose(x=0.03, yaw=math.pi / 2, frame=2, received=0.01), now=0.01
    )

    assert zero_yaw_command.fb < 0
    assert ninety_yaw_command.lr < 0
    assert abs(ninety_yaw_command.lr) > abs(ninety_yaw_command.fb)


def test_third_distinct_fresh_frame_recovers_original_target():
    target = pose()
    hold = _PoseHold(target)
    assert hold.step(no_data(), now=0.01) == RC()

    assert hold.step(pose(x=0.1, frame=2, received=0.02), now=0.02) == RC()
    assert hold.step(pose(x=0.1, frame=3, received=0.03), now=0.03) == RC()
    command = hold.step(pose(x=0.1, frame=4, received=0.04), now=0.04)

    assert command.fb < 0


def test_recovery_resumes_original_target_with_derivative_reset():
    hold = _PoseHold(pose())
    assert hold.step(no_data(), now=0.01) == RC()

    hold.step(pose(x=0.04, frame=2, received=0.02), now=0.02)
    hold.step(pose(x=0.04, frame=3, received=0.03), now=0.03)
    command = hold.step(pose(x=0.04, frame=4, received=0.04), now=0.04)

    assert command == RC(lr=1, fb=-11)


def test_repeated_frame_does_not_count_toward_recovery():
    hold = _PoseHold(pose())
    assert hold.step(no_data(), now=0.01) == RC()
    candidate = pose(x=0.1, frame=2, received=0.02)

    assert hold.step(candidate, now=0.02) == RC()
    assert hold.step(candidate, now=0.03) == RC()
    assert hold.step(pose(x=0.1, frame=3, received=0.04), now=0.04) == RC()
    command = hold.step(pose(x=0.1, frame=4, received=0.05), now=0.05)

    assert command.fb < 0


def test_stale_by_sample_timestamp_returns_neutral_even_if_labeled_valid():
    hold = _PoseHold(pose())
    old_but_labeled_valid = pose(frame=2, received=0.0)

    assert hold.step(old_but_labeled_valid, now=0.081) == RC()


def test_recovery_requires_same_body_and_candidates_near_last_accepted_pose():
    hold = _PoseHold(pose())
    assert hold.step(no_data(), now=0.01) == RC()

    assert hold.step(pose(x=0.1, frame=2, received=0.02), now=0.02) == RC()
    assert hold.step(pose(rigid_body=16, frame=3, received=0.03), now=0.03) == RC()
    assert hold.step(pose(x=0.1, frame=4, received=0.04), now=0.04) == RC()
    assert hold.step(pose(x=0.1, frame=5, received=0.05), now=0.05) == RC()
    command = hold.step(pose(x=0.1, frame=6, received=0.06), now=0.06)

    assert command.fb < 0


def test_candidate_jump_resets_recovery_sequence():
    hold = _PoseHold(pose())
    assert hold.step(no_data(), now=0.01) == RC()
    assert hold.step(pose(x=0.05, frame=2, received=0.02), now=0.02) == RC()
    assert hold.step(pose(x=0.25, frame=3, received=0.03), now=0.03) == RC()
    assert hold.step(pose(x=0.05, frame=4, received=0.04), now=0.04) == RC()
    assert hold.step(pose(x=0.05, frame=5, received=0.05), now=0.05) == RC()
    command = hold.step(pose(x=0.05, frame=6, received=0.06), now=0.06)

    assert command.fb < 0


def test_recovery_deadline_is_exclusive_and_timeout_latches():
    hold = _PoseHold(pose())
    assert hold.step(no_data(), now=1.0) == RC()

    with pytest.raises(TimeoutError):
        hold.step(pose(frame=2, received=1.2), now=1.2)
    with pytest.raises(TimeoutError):
        hold.step(pose(frame=3, received=1.21), now=1.21)


def test_newer_frame_with_quantised_equal_receive_stamp_is_not_a_tracking_loss():
    # Windows monotonic() is quantised to 15.6 ms, so two 120 Hz frames can share a stamp.
    controller = _PoseHold(pose(frame=1, received=1.0))
    assert controller.step(pose(x=0.001, frame=2, received=1.0), now=1.0) == RC()
    assert not controller.recovering
    controller.step(pose(x=0.002, frame=3, received=1.016), now=1.02)
    assert not controller.recovering and math.isfinite(controller.velocity_xyz_m_s[0])


RESPONSE = ((0.0, 0.0129), (0.0129, 0.0))


def test_integral_removes_steady_error_and_does_not_wind_up_in_saturation():
    from drone_capture.trajectory import MotionReference

    target = MotionReference((0.0, 0.0, 0.0), 0.0)
    plain = _PoseHold(pose(received=0.0), rc_limit=10, horizontal_response=RESPONSE)
    integral = _PoseHold(pose(received=0.0), rc_limit=10, horizontal_response=RESPONSE, integral_gain=0.1)
    # A constant 10 cm lag: proportional action alone gives 0.05 m/s, i.e. FB 3.9 -> 4.
    for i in range(1, 201):
        sample = pose(x=-0.1, frame=i + 1, received=i / 20)
        command, boosted = plain.step(sample, now=i / 20, reference=target), \
            integral.step(sample, now=i / 20, reference=target)
    assert command == RC(fb=4)
    assert boosted.fb == 10  # integration stops once P + I reaches the RC cap
    assert 0.07 < integral._integral[0] < 0.08
    saturated = _PoseHold(pose(x=-1.0, received=0.0), rc_limit=10, horizontal_response=RESPONSE, integral_gain=0.1)
    for i in range(1, 201):
        saturated.step(pose(x=-1.0, frame=i + 1, received=i / 20), now=i / 20, reference=target)
    assert saturated._integral == (0.0, 0.0)
    with pytest.raises(ValueError, match="gain"):
        _PoseHold(pose(), integral_gain=-1.0)

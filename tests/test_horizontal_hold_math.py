import math
import pytest
from scripts.flight.horizontal_hold import Velocity, check_volume, horizontal_rc

@pytest.mark.parametrize('yaw,expected', [(0,(0,2)), (90,(2,0)), (-90,(-2,0)), (180,(0,-2))])
def test_world_x_command(yaw, expected):
    assert horizontal_rc((0.1,0),(0,0),yaw) == expected

@pytest.mark.parametrize('yaw', range(-180,181,15))
def test_direction_and_cap(yaw):
    lr, fb = horizontal_rc((2,0),(0,0),yaw)
    assert max(abs(lr),abs(fb)) <= 4
    a = math.radians(yaw)
    assert math.cos(a)*fb + math.sin(a)*lr > 0
    assert abs(-math.sin(a)*fb + math.cos(a)*lr) <= 0.71

def test_damping():
    assert horizontal_rc((0,0),(0.5,0),0) == (0,-4)


@pytest.mark.parametrize("heading", [-179, -90, -35, 0, 90, 165])
def test_marker_frame_rotated_once_into_sdk_channels(heading):
    from drone_capture.flight.optitrack_hold import _read_pose
    from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
    from drone_capture.flight.horizontal_hold_math import NOSE_AXIS

    angle = math.radians(heading)
    m = OptiTrackMeasurement(15, 1, 0., 1., 0., 0., math.sin(angle/2), 0., math.cos(angle/2),
                             True, True, 1., 1., 1)
    current = _read_pose(OptiTrackSnapshot(OptiTrackSampleState.VALID, m, 0., 1), 1., nose_axis=NOSE_AXIS)
    # Rotate marker +X (right) and -Z (forward) into world XZ.
    right = (.1 * math.cos(angle), -.1 * math.sin(angle))
    forward = (-.1 * math.sin(angle), -.1 * math.cos(angle))
    assert horizontal_rc(right, (0, 0), current.yaw) == (2, 0)
    assert horizontal_rc(forward, (0, 0), current.yaw) == (0, 2)

def test_velocity_repeated_timestamp():
    v = Velocity()
    assert v.update((0,0),1) == (0,0)
    assert v.update((1,0),1) == (0,0)
    assert v.update((0.03,0),1.1) == pytest.approx((0.1,0))
    with pytest.raises(ValueError):
        v.update((0,0),0)

def test_volume():
    check_volume((0.2,0.8,0.1),(0,0,0))
    for p in [(0.51,0.8,0),(0,0.2,0),(0,1.6,0)]:
        with pytest.raises(RuntimeError):
            check_volume(p,(0,0,0))


from types import SimpleNamespace
from scripts.flight.horizontal_hold import PoseGuard


def pose(position, frame, *, body=15, stream=0, yaw=0):
    return SimpleNamespace(position=position, frame=frame, received=frame / 120,
                           body=body, stream=stream, yaw=yaw)


def continuous(previous, current):
    return (previous.body == current.body
            and math.dist(previous.position, current.position) <= 0.15
            and abs((current.yaw - previous.yaw + 180) % 360 - 180) <= 20)


def ground_guard():
    guard = PoseGuard(pose((0, 0, 0), 0), continuous)
    guard.accept(pose((0, 0, 0), 1), False)
    return guard


def test_normal_takeoff_is_not_a_tracking_jump():
    guard = ground_guard()
    p = pose((0.08, 0.8, 0.10), 480)
    assert guard.accept(p, True) == p
    guard.accept(pose((0.09, 0.8, 0.10), 486), True)
    with pytest.raises(RuntimeError, match="within phase"):
        guard.accept(pose((0.30, 0.8, 0.10), 492), True)


@pytest.mark.parametrize("p,match", [
    (None, "fresh"),
    (pose((0, 0.8, 0), 480, body=16), "body or stream"),
    (pose((0, 0.8, 0), 480, stream=1), "body or stream"),
    (pose((0, 0.8, 0), 0), "regressed"),
    (pose((0, 0.8, 0), 1), "new pose"),
    (pose((0, 0.8, 0), 480, yaw=25), "yaw"),
    (pose((0.51, 0.8, 0), 480), "Horizontal"),
    (pose((0, 1.6, 0), 480), "height"),
    (pose((0, 0.1, 0), 480), "height"),
])
def test_takeoff_does_not_bypass_other_guards(p, match):
    with pytest.raises(RuntimeError, match=match):
        ground_guard().accept(p, True)


from scripts.flight.horizontal_hold import HoldSettings, parse_args


def test_early_activation_and_fixed_duration():
    args, settings = parse_args(["--baseline-s", "0"])
    assert not args.fly
    assert settings.active(0, False)
    assert settings.duration(False) == 4
    assert not HoldSettings().active(1.99, False)
    assert HoldSettings().active(2, False)
    assert HoldSettings().duration(False) == 6
    assert not HoldSettings().active(2, True)


def test_configured_gains_and_cap():
    settings = HoldSettings(kp=10, kd=0, rc_limit=2)
    assert horizontal_rc((0.1, 0), (0, 0), 0, settings) == (0, 1)
    assert horizontal_rc((0, 0), (1, 0), 0, settings) == (0, 0)
    assert horizontal_rc((1, 0), (0, 0), 0, settings) == (0, 2)


@pytest.mark.parametrize("argv", [
    ["--kp", "21"], ["--kp", "nan"], ["--kp", "-1"],
    ["--kd", "9"], ["--kd", "inf"], ["--kd", "-1"],
    ["--rc-limit", "5"], ["--rc-limit", "0"],
    ["--baseline-s", "-1"], ["--baseline-s", "3"],
    ["--baseline-s", "nan"], ["--baseline-only", "--baseline-s", "0"],
])
def test_reject_invalid_settings(argv):
    with pytest.raises(SystemExit) as exc:
        parse_args(argv)
    assert exc.value.code == 2


def test_land_travel_covers_recorded_landings_and_scales_with_height():
    from drone_capture.flight.horizontal_hold_math import land_travel_s
    # 17 Dec: 2.49 s from 0.749 m and 2.52 s from 0.772 m (LAND request to touchdown).
    assert 2.49 < land_travel_s(.749) < 2.49 + .3
    assert 2.52 < land_travel_s(.772) < 2.52 + .3
    assert land_travel_s(-.01) == land_travel_s(0.) < land_travel_s(.3) < land_travel_s(1.)
    with pytest.raises(ValueError):
        land_travel_s(float("nan"))


def test_projection_requests_land_before_constant_velocity_touchdown_reaches_radius():
    from drone_capture.flight.horizontal_hold_math import HARD_RADIUS, land_travel_s, projected_touchdown_offset
    # Regression: a 2.5 s constant-velocity projection of exactly 0.5 m (session_8 replay
    # trigger) put the expected touchdown on the radius; descent drift then exceeds it.
    offset, speed = .29, .084
    assert offset + 2.5 * speed == pytest.approx(HARD_RADIUS, abs=.001)
    assert projected_touchdown_offset((offset, 0.), (speed, 0.), .74) >= HARD_RADIUS + .1
    # Both recorded touchdowns stayed within the margin of their constant-velocity points.
    for height, miss in ((.749, .098), (.772, .062)):
        t = land_travel_s(height)
        assert projected_touchdown_offset((0., 0.), (0., 0.), height) >= miss
        assert projected_touchdown_offset((0., 0.), (.1, 0.), height) == pytest.approx(.1 * t + .5 * .03 * t * t)


def test_liftoff_lurch_low_above_pad_does_not_project_past_radius():
    from drone_capture.flight.horizontal_hold_math import HARD_RADIUS, projected_touchdown_offset
    # session_8 at 1.0 s: 3.6 cm offset, 12.7 cm/s, 0.11 m above the pad.
    assert projected_touchdown_offset((.036, 0.), (.127, 0.), .11) < HARD_RADIUS - .2


def test_projection_rejects_nonfinite_input():
    from drone_capture.flight.horizontal_hold_math import projected_touchdown_offset
    with pytest.raises(ValueError):
        projected_touchdown_offset((0., float("inf")), (0., 0.), .8)

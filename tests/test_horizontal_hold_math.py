import math
import pytest
from scripts.test_horizontal_hold import Velocity, check_volume, horizontal_rc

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
from scripts.test_horizontal_hold import PoseGuard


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

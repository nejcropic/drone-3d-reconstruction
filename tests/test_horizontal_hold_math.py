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

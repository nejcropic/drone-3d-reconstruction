import importlib.util
from pathlib import Path


def replay(rows):
    path = Path(__file__).resolve().parents[1] / "scripts" / "simulation" / "replay_orbit.py"
    spec = importlib.util.spec_from_file_location("replay_orbit", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module.replay(rows)


def sample(index, *, radial=0.0, yaw=0.0, valid=True, age=0.0):
    return {
        "elapsed": str(index),
        "tracking_valid": str(valid),
        "pose_age": str(age),
        "radial_error": str(radial),
        "ey": "0",
        "yaw": str(yaw),
        "yaw_ref": "-179",
    }


def test_slowdown_uses_wrapped_yaw_and_requires_three_low_error_samples():
    rows = [
        sample(1, yaw=179),
        sample(2, yaw=179, radial=-0.026),
        sample(3, yaw=179, radial=0.019),
        sample(4, yaw=159),
        sample(5, yaw=179),
        sample(6, yaw=179),
        sample(7, yaw=179),
    ]
    decisions = list(replay(rows))
    assert [r["state"] for r in decisions] == ["normal", "slow", "slow", "slow", "slow", "slow", "normal"]
    assert [r["reason"] for r in decisions[1:4]] == ["radial_error", "settling", "yaw_error"]
    assert decisions[0]["yaw_error_deg"] == 2


def test_invalid_and_stale_poses_block_capture_and_reset_recovery():
    rows = [
        sample(1, yaw=179),
        sample(2, valid=False, yaw=179),
        sample(3, yaw=179),
        sample(3.05, age=0.05, yaw=179),  # The same pose as sample 3.
        sample(4, age=0.081, yaw=179),
        sample(5, yaw=179),
        sample(6, yaw=179),
        sample(7, yaw=179, radial=0.026),
    ]
    decisions = list(replay(rows))
    assert [r["capture_allowed"] for r in decisions] == [True, False, False, False, False, False, False, True]
    assert [r["reason"] for r in decisions[1:6]] == [
        "invalid_tracking", "reacquiring", "reacquiring", "stale_pose", "reacquiring"
    ]
    assert [r["recovery_streak"] for r in decisions[2:5]] == [1, 1, 0]
    assert decisions[-1]["state"] == "slow"
    assert decisions[-1]["speed_scale"] == 0.5

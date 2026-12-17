"""Simulate travel between the first two waypoints read from CSV on stdin."""

import csv
from dataclasses import replace
from itertools import islice
import math
import sys

from drone_capture.flight.optitrack_hold import _FB_X, _FB_Z, _LR_X, _LR_Z, _PoseHold
from drone_capture.models import RC
from examples.drone.simulate_optitrack_hold import _simulated_pose


def pose(frame, position, yaw):
    snapshot = _simulated_pose(frame, frame / 20, position[0])
    return replace(snapshot, measurement=replace(
        snapshot.measurement, y_m=position[1], z_m=position[2],
        qy=math.sin(yaw / 2), qw=math.cos(yaw / 2),
    ))


def advance(position, yaw, command):
    lr, fb, ud, _ = command.channels
    local_x = lr * _LR_X + fb * _FB_X
    local_z = lr * _LR_Z + fb * _FB_Z
    vx = math.cos(yaw) * local_x + math.sin(yaw) * local_z
    vz = -math.sin(yaw) * local_x + math.cos(yaw) * local_z
    vy = ud / (170 if ud >= 0 else 200)
    return tuple(value + velocity / 20
                 for value, velocity in zip(position, (vx, vy, vz)))


def simulate(start, target, yaw, *, freeze_tracking=False):
    """Run at 20 Hz with an ideal velocity model and a simulated landing."""
    hold = _PoseHold(pose(0, start, yaw), target_position=target)
    position = start
    snapshot = pose(1, start, yaw)
    command = RC()
    outcome = "mission timeout"
    try:
        for frame in range(1, 201):
            now = frame / 20
            if not freeze_tracking:
                snapshot = pose(frame, position, yaw)
            command = hold.step(snapshot, now=now)
            if freeze_tracking and frame >= 3 and any(command.channels):
                raise RuntimeError("Expected neutral RC after the pose became stale.")
            if math.dist(position, target) <= 0.02:
                outcome = "target reached"
                break

            position = advance(position, yaw, command)
    except TimeoutError:
        outcome = "tracking timeout"
    finally:
        # Model the executor's cleanup without opening a transport.
        command = RC()
        print(f"Simulated landing requested with RC {command.channels}")
    return outcome, now, math.dist(position, target)


def main():
    rows = list(islice(csv.DictReader(sys.stdin), 2))
    if len(rows) < 2:
        raise SystemExit("The CSV must contain at least two waypoints.")
    start, target = (
        tuple(float(row[key]) for key in ("x_m", "y_m", "z_m")) for row in rows
    )
    yaw = math.atan2(-float(rows[0]["look_z"]), float(rows[0]["look_x"]))
    print(f"Distance: {math.dist(start, target):.3f} m")

    for freeze_tracking, expected in ((False, "target reached"), (True, "tracking timeout")):
        outcome, seconds, error = simulate(start, target, yaw, freeze_tracking=freeze_tracking)
        print(f"{outcome}: {seconds:.2f} s, remaining error {error:.3f} m")
        if outcome != expected:
            raise SystemExit(f"Expected {expected}, got {outcome}.")


if __name__ == "__main__":
    main()

"""Probe pose corrections for the first two waypoints read from CSV on stdin."""

import csv
from dataclasses import replace
from itertools import islice
import math
import sys

from drone_capture._optitrack_hold import _PoseHold
from drone_capture.models import OptiTrackSampleState, OptiTrackSnapshot
from examples.drone.simulate_optitrack_hold import _simulated_pose


def pose(frame, position, yaw):
    snapshot = _simulated_pose(frame, frame / 20, position[0])
    return replace(snapshot, measurement=replace(
        snapshot.measurement, y_m=position[1], z_m=position[2],
        qy=math.sin(yaw / 2), qw=math.cos(yaw / 2),
    ))


def main():
    rows = list(islice(csv.DictReader(sys.stdin), 2))
    if len(rows) < 2:
        raise SystemExit("The CSV must contain at least two waypoints.")
    start, target = (
        tuple(float(row[key]) for key in ("x_m", "y_m", "z_m")) for row in rows
    )
    yaw = math.atan2(-float(rows[0]["look_z"]), float(rows[0]["look_x"]))
    print(f"Distance: {math.dist(start, target):.3f} m")

    hold = _PoseHold(pose(0, target, yaw))
    correction = hold.step(pose(1, start, yaw), now=0.05)
    if not any(correction.channels):
        raise SystemExit("Expected a nonzero initial correction.")
    print(f"Initial RC correction: {correction.channels}")

    missing = OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 0)
    for frame in range(2, 6):
        if any(hold.step(missing, now=frame / 20).channels):
            raise SystemExit("Expected zero correction during tracking loss.")
    try:
        hold.step(missing, now=0.30)
    except TimeoutError:
        print("Tracking loss: neutral corrections, then timeout.")
    else:
        raise SystemExit("Expected a timeout after prolonged tracking loss.")


if __name__ == "__main__":
    main()

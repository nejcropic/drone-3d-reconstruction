"""Follow an ordered CSV waypoint list in the offline velocity model."""

import csv
import math
import sys

from drone_capture.flight.optitrack_hold import _PoseHold
from examples.drone.simulate_trajectory_segment import advance, pose


def follow_waypoints(points, yaw):
    """Yield the point index, elapsed seconds, and arrival error in metres."""
    position = points[0]
    hold = _PoseHold(pose(0, position, yaw))
    frame = 0
    for index, target in enumerate(points[1:], start=2):
        hold.set_target_position(target)
        deadline = frame + 200
        while (error := math.dist(position, target)) > 0.02:
            if frame >= deadline:
                raise TimeoutError(f"Waypoint {index} did not converge within 10 s.")
            frame += 1
            command = hold.step(pose(frame, position, yaw), now=frame / 20)
            position = advance(position, yaw, command)
        yield index, frame / 20, error


def main():
    rows = list(csv.DictReader(sys.stdin))
    if len(rows) < 2:
        raise SystemExit("The CSV must contain at least two waypoints.")
    points = [tuple(float(row[key]) for key in ("x_m", "y_m", "z_m")) for row in rows]
    if not all(math.isfinite(value) for point in points for value in point):
        raise SystemExit("Waypoint coordinates must be finite.")
    yaw = math.atan2(-float(rows[0]["look_z"]), float(rows[0]["look_x"]))
    for index, elapsed, error in follow_waypoints(points, yaw):
        print(f"Waypoint {index}: {elapsed:.2f} s, error {error:.3f} m")


if __name__ == "__main__":
    main()

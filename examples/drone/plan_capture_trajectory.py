"""Print an offline camera capture plan for the trajectory in config.yaml."""

import csv
from itertools import chain
from pathlib import Path
import sys

from drone_capture.config import load_trajectory_config
from drone_capture.trajectory import plan_capture_trajectory


def main() -> None:
    writer = csv.writer(sys.stdout, lineterminator="\n")
    try:
        settings = load_trajectory_config(Path("config.yaml"))
        waypoints = plan_capture_trajectory(**settings)
        first = next(waypoints)
    except (OSError, ValueError) as error:
        raise SystemExit(str(error)) from error

    writer.writerow(("waypoint", "x_m", "y_m", "z_m", "look_x", "look_z", "capture"))
    for index, waypoint in enumerate(chain((first,), waypoints), start=1):
        writer.writerow((index, waypoint.x_m, waypoint.y_m, waypoint.z_m,
                         waypoint.look_x, waypoint.look_z, int(waypoint.capture)))


if __name__ == "__main__":
    main()

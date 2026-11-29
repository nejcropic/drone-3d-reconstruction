"""Offline camera waypoints in the Y-up OptiTrack coordinate system."""

from collections.abc import Iterator
from dataclasses import dataclass
import math


@dataclass(frozen=True)
class CaptureWaypoint:
    x_m: float
    y_m: float
    z_m: float
    look_x: float
    look_z: float
    capture: bool


def plan_capture_trajectory(
    *, pattern: str, center_xz_m: tuple[float, float], radius_m: float,
    heights_y_m: tuple[float, ...], view_count: int,
) -> Iterator[CaptureWaypoint]:
    """Generate a validated configuration's waypoints in traversal order."""
    zigzag = pattern == "vertical_zigzag" and len(heights_y_m) > 1
    levels = (*heights_y_m, *heights_y_m[-2::-1]) if zigzag else heights_y_m
    arc_count = len(levels) - int(zigzag)
    transition_count = len(levels) - 1
    # Keep one capture halfway through each vertical leg. In a zigzag, the
    # end of each arc is also a new view before changing height.
    arc_views = view_count - transition_count - (arc_count if zigzag else 0)
    views_per_arc, extra_views = divmod(arc_views, arc_count)
    if views_per_arc < (2 if zigzag else 3):
        raise ValueError("trajectory.view_count je premajhen za izbrano pot in število višin.")

    center_x, center_z = center_xz_m

    def waypoint(turns: float, y_m: float, capture: bool) -> CaptureWaypoint:
        angle = math.tau * (turns % 1)
        x, z = math.cos(angle), math.sin(angle)
        return CaptureWaypoint(center_x + radius_m * x, y_m, center_z + radius_m * z, -x, -z, capture)

    for index, height in enumerate(levels[:arc_count]):
        start, end = (index / arc_count, (index + 1) / arc_count) if zigzag else (0.0, 1.0)
        count = views_per_arc + (index < extra_views)
        for step in range(count):
            yield waypoint(start + (end - start) * step / count, height, True)
        yield waypoint(end, height, zigzag)

        if index < transition_count:
            next_height = levels[index + 1]
            yield waypoint(end, height / 2 + next_height / 2, True)

    if zigzag:
        yield waypoint(1.0, levels[-1], False)

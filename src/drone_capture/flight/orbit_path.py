"""Ring path around the object, what the fixed camera sees on it, and its adaptive speed.

Pure math in Motive coordinates (+Y up); no hardware imports.
"""

import math

from drone_capture.trajectory import CaptureWaypoint

SEGMENT_DEG = 3.0
# The reference continues past the last 360 deg so a lagging aircraft still completes the circle.
OVERLAP_DEG = 12.0
# Missing arcs are flown with this margin on both sides to join the views already recorded.
ARC_MARGIN_DEG = 5.0

# Tello camera, from both recorded flights with a COLMAP model (docs/lab/2026-12-21_kalibracija_na_letih.md):
# optical axis 14 deg below the horizontal; focal length 0.96 of the 960 px image width, 720 rows.
CAMERA_TILT_DEG = 14.0
HALF_VERTICAL_FOV_DEG = 21.3


def ring_waypoints(options, start_deg):
    """Waypoints from azimuth start_deg: full circles at every height, or only options['arcs'].

    All motion between two views stays on the ring or on its vertical, never across the object.
    """
    direction = options.get("direction", 1)
    cx, cz = options["center_xz_m"]
    radius = options["radius_m"]
    heights = options.get("heights_y_m") or [options["height_y_m"]]
    arcs = options.get("arcs")
    points = []
    travelled = 0.0  # degrees along the flight direction

    def add(height):
        a = math.radians(start_deg + direction * travelled)
        x, z = math.cos(a), math.sin(a)
        points.append(CaptureWaypoint(cx + radius * x, height, cz + radius * z, -x, -z, False))

    def sweep(height, degrees):
        nonlocal travelled
        begin, count = travelled, max(1, math.ceil(abs(degrees) / SEGMENT_DEG - 1e-9))
        for i in range(1, count + 1):
            travelled = begin + (degrees if i == count else math.copysign(i * SEGMENT_DEG, degrees))
            add(height)

    if not arcs:
        for index, height in enumerate(heights):
            add(height)
            sweep(height, 360 + (OVERLAP_DEG if index == len(heights) - 1 else 0))
        return points

    def offset(arc):
        """Shortest travel, forwards or backwards, from the current azimuth to the entry of the arc."""
        first = arc["start_deg"] + (arc["span_deg"] if direction < 0 else 0)
        return (direction * (first - start_deg) - ARC_MARGIN_DEG - travelled + 180) % 360 - 180

    pending = list(arcs)
    while pending:
        height = min((a["height_y_m"] for a in pending), key=lambda h: abs(h - points[-1].y_m) if points else h)
        arc = min((a for a in pending if a["height_y_m"] == height), key=lambda a: abs(offset(a)))
        pending.remove(arc)
        add(height)
        if offset(arc):
            sweep(height, offset(arc))
        sweep(height, min(arc["span_deg"] + 2 * ARC_MARGIN_DEG, 360 + OVERLAP_DEG))
    return points


def visible_band_m(height, distance, tilt_deg=CAMERA_TILT_DEG):
    """Lowest and highest Y in view at a horizontal distance from the camera at the given height."""
    return tuple(height + distance * math.tan(math.radians(a - tilt_deg))
                 for a in (-HALF_VERTICAL_FOV_DEG, HALF_VERTICAL_FOV_DEG))


def _good(value, best, worst):
    """Fuzzy membership: 1 at or below best, 0 at or above worst, linear between."""
    return max(0.0, min(1.0, (worst - value) / (worst - best)))


class AdaptiveSpeed:
    """Slow the reference while tracking, heading or image sharpness is poor. Never above the plan speed.

    The rule is fuzzy AND: the worst of the three memberships sets the speed. Slower motion gives
    the controller time to converge and records more frames per view when some are blurred.
    """

    MIN_SCALE = 0.4

    def __init__(self):
        self.scale = 1.0

    def update(self, dt, *, error_m, yaw_error_deg, relative_sharpness=None, required_scale=0.0):
        """required_scale is the slowest speed that still finishes in the flight budget."""
        good = min(_good(error_m, 0.04, 0.10), _good(yaw_error_deg, 3.0, 8.0),
                   1.0 if relative_sharpness is None else _good(1 - relative_sharpness, 0.2, 0.6))
        wanted = max(self.MIN_SCALE + (1 - self.MIN_SCALE) * good, required_scale)
        # Slow down within half a second, recover over two: no speed hunting at 20 Hz.
        self.scale += (wanted - self.scale) * dt / ((0.5 if wanted < self.scale else 2.0) + dt)
        self.scale = min(1.0, max(self.scale, min(1.0, required_scale)))
        return self.scale

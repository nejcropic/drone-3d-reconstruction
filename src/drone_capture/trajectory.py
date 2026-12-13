"""Camera waypoints and time-based references in Y-up OptiTrack coordinates."""

from bisect import bisect_right
from collections.abc import Iterable, Iterator
from dataclasses import dataclass
import math

Vector = tuple[float, float, float]


@dataclass(frozen=True)
class CaptureWaypoint:
    x_m: float
    y_m: float
    z_m: float
    look_x: float
    look_z: float
    capture: bool

    @property
    def yaw_deg(self) -> float:
        if not math.isfinite(math.hypot(self.look_x, self.look_z)) or not (self.look_x or self.look_z):
            raise ValueError("Smer pogleda mora biti končna in neničelna.")
        return math.degrees(math.atan2(-self.look_z, self.look_x))


def _angle_delta(target: float, current: float) -> float:
    return (target - current + 180) % 360 - 180


@dataclass(frozen=True)
class MotionReference:
    position: Vector
    yaw_deg: float
    velocity: Vector = (0.0, 0.0, 0.0)
    yaw_rate_deg_s: float = 0.0

    def __post_init__(self):
        if (len(self.position) != 3 or len(self.velocity) != 3
                or not all(map(math.isfinite, (*self.position, *self.velocity, self.yaw_deg, self.yaw_rate_deg_s)))):
            raise ValueError("Referenca zahteva končne koordinate, zasuk in hitrosti.")


class TimedTrajectory:
    """Linear segments with synchronized translation and shortest-path yaw."""

    def __init__(self, points: Iterable[CaptureWaypoint], *, speed_m_s: float, yaw_rate_deg_s: float,
                 ramp_seconds: float = 0.0):
        if not all(math.isfinite(v) and v > 0 for v in (speed_m_s, yaw_rate_deg_s)):
            raise ValueError("Hitrosti poti morajo biti končne in pozitivne.")
        if not math.isfinite(ramp_seconds) or ramp_seconds < 0:
            raise ValueError("Čas pospeševanja mora biti končen in nenegativen.")
        self._times = []
        self._segments = []
        self.duration = 0.0
        waypoint_progress = []
        previous = None
        for point in points:
            target = MotionReference((point.x_m, point.y_m, point.z_m), point.yaw_deg)
            if previous is not None:
                delta = _angle_delta(target.yaw_deg, previous.yaw_deg)
                seconds = max(math.dist(previous.position, target.position) / speed_m_s,
                              abs(delta) / yaw_rate_deg_s)
                if seconds:
                    vx, vy, vz = ((b - a) / seconds for a, b in zip(previous.position, target.position))
                    self._times.append(self.duration)
                    self._segments.append(MotionReference(previous.position, previous.yaw_deg,
                                                          (vx, vy, vz), delta / seconds))
                    self.duration += seconds
            waypoint_progress.append(self.duration)
            previous = target
        if previous is None or not self._segments or not math.isfinite(self.duration):
            raise ValueError("Pot zahteva vsaj dve različni točki in končno trajanje.")
        self._end = previous
        self._ramp = min(ramp_seconds, self.duration)
        self.duration += self._ramp
        self.waypoint_times = tuple(self._time_at_progress(t) for t in waypoint_progress)

    def _time_at_progress(self, progress: float) -> float:
        """Invert the trapezoidal profile for an un-ramped segment time."""
        base_duration = self.duration - self._ramp
        if progress < self._ramp / 2:
            return math.sqrt(2 * self._ramp * progress)
        if progress > base_duration - self._ramp / 2:
            return self.duration - math.sqrt(2 * self._ramp * max(0.0, base_duration - progress))
        return progress + self._ramp / 2

    def at(self, elapsed: float) -> MotionReference:
        if not math.isfinite(elapsed) or elapsed < 0:
            raise ValueError("Čas poti mora biti končen in nenegativen.")
        if elapsed >= self.duration:
            return self._end
        # Integrate a trapezoidal speed profile over the entire polyline.
        scale = 1.0
        remaining = self.duration - elapsed
        if elapsed < self._ramp:
            scale = elapsed / self._ramp
            elapsed *= scale / 2
        elif remaining < self._ramp:
            scale = remaining / self._ramp
            elapsed = self.duration - self._ramp - remaining * scale / 2
        else:
            elapsed -= self._ramp / 2
        index = bisect_right(self._times, elapsed) - 1
        segment = self._segments[index]
        dt = elapsed - self._times[index]
        x, y, z = (p + v * dt for p, v in zip(segment.position, segment.velocity))
        vx, vy, vz = segment.velocity
        return MotionReference((x, y, z),
                               segment.yaw_deg + segment.yaw_rate_deg_s * dt,
                               (vx * scale, vy * scale, vz * scale), segment.yaw_rate_deg_s * scale)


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

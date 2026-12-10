"""Jan's pose-hold feedback and tracking recovery, for offline simulation."""

from dataclasses import dataclass, replace
import math

from .models import OptiTrackSampleState, OptiTrackSnapshot, RC

_MAX_POSE_AGE = 0.08
_RECOVERY_SECONDS = 0.20
_RECOVERY_FRAMES = 3
_MAX_POSITION_JUMP = 0.15
_MAX_YAW_JUMP = 20.0

# Jan's measured X/Z response per LR and FB command at calibration yaw zero.
_LR_X, _LR_Z = -0.000733, 0.001878
_FB_X, _FB_Z = 0.001707, 0.000238
_DETERMINANT = _LR_X * _FB_Z - _FB_X * _LR_Z


@dataclass(frozen=True)
class _Pose:
    position: tuple[float, float, float]
    yaw: float
    received: float
    body: int
    stream: int
    frame: int


def _read_pose(snapshot: OptiTrackSnapshot, now: float) -> _Pose | None:
    measurement = snapshot.measurement
    if snapshot.state != OptiTrackSampleState.VALID or measurement is None:
        return None
    received = measurement.received_monotonic_seconds
    if not measurement.tracking_valid or not 0 <= now - received <= _MAX_POSE_AGE:
        return None
    position, quaternion = measurement.position_m, measurement.quaternion_xyzw
    if position is None or quaternion is None or not all(map(math.isfinite, (*position, *quaternion))):
        return None
    norm = math.hypot(*quaternion)
    if not 1e-9 <= norm < math.inf:
        return None
    x, y, z, w = (value / norm for value in quaternion)
    yaw = math.degrees(math.atan2(2 * (w * y + x * z), 1 - 2 * (y * y + z * z)))
    return _Pose(position, yaw, received, measurement.rigid_body_id,
                 measurement.session_generation, measurement.frame_number)


def _angle_delta(target: float, current: float) -> float:
    return (target - current + 180) % 360 - 180


def _continuous(previous: _Pose, current: _Pose) -> bool:
    return (current.body == previous.body
            and math.dist(previous.position, current.position) <= _MAX_POSITION_JUMP
            and abs(_angle_delta(current.yaw, previous.yaw)) <= _MAX_YAW_JUMP)


class _PoseHold:
    """Consume latest snapshots at 20 Hz without owning sockets or sending RC."""

    def __init__(self, reference: OptiTrackSnapshot, *, rc_limit: int = 20,
                 target_position: tuple[float, float, float] | None = None):
        if type(rc_limit) is not int or not 1 <= rc_limit <= 100:
            raise ValueError("Meja RC mora biti celo število od 1 do 100.")
        sample = reference.measurement
        target = _read_pose(reference, sample.received_monotonic_seconds) if sample else None
        if target is None or reference.age_seconds is None or not 0 <= reference.age_seconds <= _MAX_POSE_AGE:
            raise ValueError("Držanje točke zahteva veljavno svežo referenčno pozo.")
        self._last = target
        self._target = target if target_position is None else replace(target, position=target_position)
        self._last_tick = target.received
        self._rc_limit = rc_limit
        self._velocity = (0.0, 0.0, 0.0, 0.0)
        self._recovery_deadline: float | None = None
        self._candidate: _Pose | None = None
        self._candidate_count = 0
        self._timed_out = False

    def set_target_position(self, position: tuple[float, float, float]) -> None:
        self._target = replace(self._target, position=position)

    def step(self, snapshot: OptiTrackSnapshot, *, now: float) -> RC:
        if not math.isfinite(now) or now < self._last_tick:
            raise ValueError("Čas krmiljenja mora naraščati monotono.")
        self._last_tick = now
        if self._timed_out or (self._recovery_deadline is not None and now >= self._recovery_deadline):
            self._timed_out = True
            raise TimeoutError("OptiTrack sledenje se ni obnovilo v 0,20 s.")

        pose = _read_pose(snapshot, now)
        if pose is not None and self._recovery_deadline is None and _continuous(self._last, pose):
            if pose == self._last:
                return self._command(pose)
            if (pose.stream == self._last.stream and pose.frame > self._last.frame
                    and pose.received > self._last.received):
                self._update_velocity(pose)
                self._last = pose
                return self._command(pose)

        if self._recovery_deadline is None:
            # Avoid an extra cycle if floating-point addition rounds the deadline up.
            self._recovery_deadline = math.nextafter(now + _RECOVERY_SECONDS, -math.inf)
        return self._recover(pose)

    def _recover(self, pose: _Pose | None) -> RC:
        if pose is None or pose.received <= self._last.received or not _continuous(self._last, pose):
            self._candidate = None
            self._candidate_count = 0
            return RC()

        candidate = self._candidate
        if candidate is not None and pose == candidate:
            return RC()
        if candidate is not None and (pose.received <= candidate.received or not _continuous(candidate, pose)):
            self._candidate = None
            self._candidate_count = 0
            return RC()
        if candidate is None or pose.stream != candidate.stream or pose.frame < candidate.frame:
            self._candidate_count = 0
        elif pose.frame == candidate.frame:
            return RC()

        self._candidate = pose
        self._candidate_count += 1
        if self._candidate_count < _RECOVERY_FRAMES:
            return RC()

        self._last = pose
        self._velocity = (0.0, 0.0, 0.0, 0.0)
        self._recovery_deadline = None
        self._candidate = None
        self._candidate_count = 0
        return self._command(pose)

    def _update_velocity(self, pose: _Pose) -> None:
        elapsed = pose.received - self._last.received
        delta = tuple(value - previous for value, previous in zip(pose.position, self._last.position))
        delta += (_angle_delta(pose.yaw, self._last.yaw),)
        self._velocity = tuple(
            filtered + (change - elapsed * filtered) / (tau + elapsed)
            for filtered, change, tau in zip(self._velocity, delta, (0.20, 0.10, 0.20, 0.20))
        )

    def _command(self, pose: _Pose) -> RC:
        ex, ey, ez = (target - actual for target, actual in zip(self._target.position, pose.position))
        vx, vy, vz, yaw_rate = self._velocity
        world_x = 0.50 * ex - 0.34 * vx
        world_z = 0.50 * ez - 0.34 * vz
        yaw = math.radians(pose.yaw)
        # Rotate the desired motion back to the calibration yaw before solving LR/FB.
        x = math.cos(yaw) * world_x - math.sin(yaw) * world_z
        z = math.sin(yaw) * world_x + math.cos(yaw) * world_z
        lr = (x * _FB_Z - z * _FB_X) / _DETERMINANT
        fb = (z * _LR_X - x * _LR_Z) / _DETERMINANT
        vertical = 0.65 * ey - 0.36 * vy
        ud = vertical * (170 if vertical >= 0 else 200)
        yaw_error = _angle_delta(self._target.yaw, pose.yaw)
        yaw_rc = (0.60 * yaw_error - 0.14 * yaw_rate) / -0.380
        return RC(*(round(max(-self._rc_limit, min(self._rc_limit, channel)))
                    for channel in (lr, fb, ud, yaw_rc)))

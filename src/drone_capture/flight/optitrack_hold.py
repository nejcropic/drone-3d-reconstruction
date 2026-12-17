"""Bounded OptiTrack feedback for stationary and moving references."""

from dataclasses import dataclass
import math

from ..models import OptiTrackSampleState, OptiTrackSnapshot, RC
from ..trajectory import MotionReference, _angle_delta

_MAX_POSE_AGE = 0.08
_RECOVERY_SECONDS = 0.20
_RECOVERY_FRAMES = 3
_MAX_POSITION_JUMP = 0.15
_MAX_YAW_JUMP = 20.0
# Stronger velocity feedback oscillated with delayed, high-gain horizontal response.
_XZ_KP = 0.50
_XZ_KD = 0.04
# Largest integral velocity correction [m/s]; the 17 Dec takeoff drift was 8-9 cm/s.
_XZ_INTEGRAL_LIMIT = 0.10

# Jan's measured X/Z response per LR and FB command at calibration yaw zero.
_LR_X, _LR_Z = -0.000733, 0.001878
_FB_X, _FB_Z = 0.001707, 0.000238
_DEFAULT_HORIZONTAL_RESPONSE = ((_LR_X, _LR_Z), (_FB_X, _FB_Z))


def _validate_horizontal_response(response):
    """Validate the LR and FB columns in the tracked rigid body's XZ frame."""
    (lr_x, lr_z), (fb_x, fb_z) = response
    determinant = lr_x * fb_z - fb_x * lr_z
    scale = math.hypot(lr_x, lr_z) * math.hypot(fb_x, fb_z)
    if not math.isfinite(scale) or scale == 0 or abs(determinant) < 0.5 * scale:
        raise ValueError("Horizontal calibration requires two independent response directions.")
    return determinant


@dataclass(frozen=True)
class _Pose:
    position: tuple[float, float, float]
    yaw: float
    received: float
    body: int
    stream: int
    frame: int


def _read_pose(snapshot: OptiTrackSnapshot, now: float, *, nose_axis="+X") -> _Pose | None:
    measurement = snapshot.measurement
    if snapshot.state != OptiTrackSampleState.VALID or measurement is None:
        return None
    received = measurement.received_monotonic_seconds
    if (not measurement.tracking_valid or not measurement.reported_tracking_valid
            or not 0 <= now - received <= _MAX_POSE_AGE
            or snapshot.age_seconds is None or not 0 <= snapshot.age_seconds <= _MAX_POSE_AGE):
        return None
    position, quaternion = measurement.position_m, measurement.quaternion_xyzw
    if position is None or quaternion is None or not all(map(math.isfinite, (*position, *quaternion))):
        return None
    norm = math.hypot(*quaternion)
    if not 1e-9 <= norm < math.inf:
        return None
    x, y, z, w = (value / norm for value in quaternion)
    # Project the tracked local nose direction onto world XZ, including tilt.
    if nose_axis == "+X":
        forward_x, forward_z = 1 - 2 * (y * y + z * z), 2 * (x * z - w * y)
    elif nose_axis == "-Z":
        forward_x, forward_z = -2 * (x * z + w * y), 2 * (x * x + y * y) - 1
    else:
        raise ValueError("Unsupported rigid-body nose axis.")
    if math.hypot(forward_x, forward_z) < 1e-6:
        return None
    yaw = math.degrees(math.atan2(-forward_z, forward_x))
    return _Pose(position, yaw, received, measurement.rigid_body_id,
                 measurement.session_generation, measurement.frame_number)


def _continuous(previous: _Pose, current: _Pose) -> bool:
    return (current.body == previous.body
            and math.dist(previous.position, current.position) <= _MAX_POSITION_JUMP
            and abs(_angle_delta(current.yaw, previous.yaw)) <= _MAX_YAW_JUMP)


class _PoseHold:
    """Consume latest snapshots at 20 Hz without owning sockets or sending RC."""

    def __init__(self, reference: OptiTrackSnapshot, *, rc_limit: int = 20,
                 target_position: tuple[float, float, float] | None = None,
                 horizontal_response=_DEFAULT_HORIZONTAL_RESPONSE, nose_axis="+X",
                 initial_velocity_xyz_m_s=(0.0, 0.0, 0.0), integral_gain=0.0,
                 kp=_XZ_KP, kd=_XZ_KD):
        if type(rc_limit) is not int or not 1 <= rc_limit <= 100:
            raise ValueError("Meja RC mora biti celo število od 1 do 100.")
        sample = reference.measurement
        self._nose_axis = nose_axis
        target = _read_pose(reference, sample.received_monotonic_seconds, nose_axis=nose_axis) if sample else None
        if target is None:
            raise ValueError("Držanje točke zahteva veljavno svežo referenčno pozo.")
        self._last = target
        self._target = MotionReference(target.position if target_position is None else target_position, target.yaw)
        self._last_tick = target.received
        self._rc_limit = rc_limit
        self._horizontal_response = horizontal_response
        self._horizontal_determinant = _validate_horizontal_response(horizontal_response)
        if len(initial_velocity_xyz_m_s) != 3 or not all(map(math.isfinite, initial_velocity_xyz_m_s)):
            raise ValueError("Invalid initial XYZ velocity.")
        self._velocity = (*map(float, initial_velocity_xyz_m_s), 0.0)
        if not all(math.isfinite(gain) and gain >= 0 for gain in (integral_gain, kp, kd)):
            raise ValueError("Invalid horizontal gain.")
        self._integral_gain, self._kp, self._kd = integral_gain, kp, kd
        self._integral = (0.0, 0.0)
        self._integrated_at = target.received
        self._recovery_deadline: float | None = None
        self._candidate: _Pose | None = None
        self._candidate_count = 0
        self._timed_out = False

    @property
    def recovering(self) -> bool:
        return self._recovery_deadline is not None

    @property
    def velocity_xyz_m_s(self) -> tuple[float, float, float]:
        return self._velocity[:3]

    def set_target_position(self, position: tuple[float, float, float]) -> None:
        self._target = MotionReference(position, self._target.yaw_deg)

    def step(self, snapshot: OptiTrackSnapshot, *, now: float, reference: MotionReference | None = None) -> RC:
        if not math.isfinite(now) or now < self._last_tick:
            raise ValueError("Čas krmiljenja mora naraščati monotono.")
        self._last_tick = now
        if self._timed_out or (self._recovery_deadline is not None and now >= self._recovery_deadline):
            self._timed_out = True
            raise TimeoutError("OptiTrack sledenje se ni obnovilo v 0,20 s.")

        if reference is not None:
            self._target = reference
        pose = _read_pose(snapshot, now, nose_axis=self._nose_axis)
        if pose is not None and self._recovery_deadline is None and _continuous(self._last, pose):
            if pose == self._last:
                return self._command(pose)
            # Windows quantises receive stamps to 15.6 ms: a newer frame may share the stamp.
            if (pose.stream == self._last.stream and pose.frame > self._last.frame
                    and pose.received >= self._last.received):
                if pose.received > self._last.received:
                    self._update_velocity(pose)
                self._last = pose
                return self._command(pose)

        if self._recovery_deadline is None:
            # Avoid an extra cycle if floating-point addition rounds the deadline up.
            self._recovery_deadline = math.nextafter(now + _RECOVERY_SECONDS, -math.inf)
        return self._recover(pose)

    def _recover(self, pose: _Pose | None) -> RC:
        if (pose is None or pose.received <= self._last.received or not _continuous(self._last, pose)
                or pose.stream < self._last.stream
                or (pose.stream == self._last.stream and pose.frame <= self._last.frame)):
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
        target = self._target
        age = self._last_tick - pose.received
        vx, vy, vz, yaw_rate = self._velocity
        ex, ey, ez = (p - measured - age * speed
                      for p, measured, speed in zip(target.position, pose.position, (vx, vy, vz)))
        # Feed forward the reference velocity and damp the filtered velocity error.
        dx, dy, dz = target.velocity
        # Integral velocity correction for a persistent drift; at most one RC period per call.
        elapsed = min(0.1, self._last_tick - self._integrated_at)
        self._integrated_at = self._last_tick
        ix, iz = (max(-_XZ_INTEGRAL_LIMIT, min(_XZ_INTEGRAL_LIMIT, value + self._integral_gain * error * elapsed))
                  for value, error in zip(self._integral, (ex, ez)))
        world_x = dx + self._kp * ex + self._kd * (dx - vx) + ix
        world_z = dz + self._kp * ez + self._kd * (dz - vz) + iz
        heading = pose.yaw + age * yaw_rate
        yaw = math.radians(heading)
        # Rotate the desired motion back to the calibration yaw before solving LR/FB.
        x = math.cos(yaw) * world_x - math.sin(yaw) * world_z
        z = math.sin(yaw) * world_x + math.cos(yaw) * world_z
        (lr_x, lr_z), (fb_x, fb_z) = self._horizontal_response
        lr = (x * fb_z - z * fb_x) / self._horizontal_determinant
        fb = (z * lr_x - x * lr_z) / self._horizontal_determinant
        # Preserve horizontal direction even if one body channel saturates.
        scale = max(1.0, abs(lr) / self._rc_limit, abs(fb) / self._rc_limit)
        if scale == 1.0:
            # Conditional integration: no windup while the horizontal command saturates.
            self._integral = (ix, iz)
        vertical = dy + 0.65 * ey + 0.36 * (dy - vy)
        ud = vertical * (170 if vertical >= 0 else 200)
        yaw_error = _angle_delta(target.yaw_deg, heading)
        rate = target.yaw_rate_deg_s
        yaw_rc = (rate + 0.60 * yaw_error + 0.14 * (rate - yaw_rate)) / -0.380
        channels = (lr / scale, fb / scale, ud, yaw_rc)
        if not all(map(math.isfinite, channels)):
            raise ValueError("Izračun RC ni končen.")
        return RC(*(round(max(-self._rc_limit, min(self._rc_limit, channel)))
                    for channel in channels))

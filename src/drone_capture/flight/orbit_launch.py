"""Takeoff supervision and measured-state handoff into the physical orbit controller."""

from dataclasses import dataclass
import math

from drone_capture.flight.optitrack_hold import _PoseHold, _continuous, _read_pose
from drone_capture.trajectory import MotionReference, _angle_delta
from drone_capture.flight.handoff_velocity import PoseHistory

# Quality gate before the approach, not a safety limit: the aircraft must hold
# the handoff pose before it is moved. Safety comes from check_landing and the
# owner's flight-volume checks.
STABILIZE_MIN_S = 2.0
STABILIZE_TIMEOUT_S = 12.0
SETTLED_FOR_S = 1.0
SETTLED_ERROR_M = 0.10
SETTLED_SPEED_M_S = 0.04
# Takeoff sag was 8-9 cm with UD = 0 on 17 Dec; heading drift is not expected.
STABILIZE_HEIGHT_M = 0.20
STABILIZE_YAW_DEG = 15.0


@dataclass(frozen=True)
class OrbitHandoff:
    reference: MotionReference
    airborne_xyz_m: tuple
    velocity_xyz_m_s: tuple
    relative_height_m: float
    estimate_samples: int
    estimate_span_s: float


class OrbitTakeoffHistory:
    """Owner-thread pose polling during the SDK reply wait, with no hardware I/O.

    Use the orbit's existing geometry checks through validate_ascent and
    validate_airborne. This class never dispatches RC.
    """

    def __init__(self, ground, *, started_at, nose_axis, validate_ascent, validate_airborne):
        if not math.isfinite(started_at) or started_at < ground.received:
            raise ValueError("Invalid takeoff start time")
        if nose_axis not in ("+X", "-Z"):
            raise ValueError("Invalid nose axis")
        self.ground = self.previous = ground
        self.started_at = started_at
        self.nose_axis = nose_axis
        self.validate_ascent = validate_ascent
        self.validate_airborne = validate_airborne
        self.history = PoseHistory()
        self.fault = None

    def observe(self, snapshot, now):
        """Fail closed on discontinuities; repeated reads of one frame are harmless."""
        if self.fault is not None:
            raise RuntimeError(self.fault)
        try:
            pose = _read_pose(snapshot, now, nose_axis=self.nose_axis)
            if pose is None:
                raise RuntimeError("Invalid takeoff pose")
            previous = self.previous
            if (pose.stream != self.ground.stream or not _continuous(previous, pose)
                    or pose.frame < previous.frame or pose.received < previous.received):
                raise RuntimeError("Discontinuous takeoff pose")
            self.validate_ascent(pose.position)
            if pose == previous:
                return pose
            if pose.frame == previous.frame:
                raise RuntimeError("Changed repeated takeoff frame")
            self.previous = pose
            if pose.received > self.started_at:
                self.history.add(pose.received, pose.position, body=pose.body,
                                 session=pose.stream, frame=pose.frame)
            return pose
        except RuntimeError as error:
            self.fault = str(error)
            raise

    def prepare(self, snapshot, now, *, horizontal_response, rc_limit, integral_gain=0.0, kp=0.5, kd=0.04):
        """Hold the measured airborne pose with a controller seeded from coherent ascent poses."""
        pose = self.observe(snapshot, now)
        self.validate_airborne(pose.position)
        if pose.position[1] <= self.ground.position[1]:
            raise RuntimeError("No measured rise after takeoff")
        estimate = self.history.estimate(now)
        if (estimate is None or estimate.position_xyz_m != pose.position
                or abs(estimate.age_s - (now - pose.received)) > 1e-9):
            raise RuntimeError("No coherent takeoff velocity estimate")
        # Start from where the aircraft is, never from the launch point it drifted away from.
        reference = MotionReference(pose.position, pose.yaw)
        controller = _PoseHold(snapshot, target_position=reference.position, nose_axis=self.nose_axis,
                               horizontal_response=horizontal_response, rc_limit=rc_limit,
                               initial_velocity_xyz_m_s=estimate.velocity_xyz_m_s, integral_gain=integral_gain,
                               kp=kp, kd=kd)
        state = OrbitHandoff(reference, pose.position, estimate.velocity_xyz_m_s,
                             pose.position[1] - self.ground.position[1], estimate.samples, estimate.span_s)
        return state, controller


class OrbitStartup:
    """Hold the handoff pose until settled, then follow the approach and the orbit.

    Pure control math. The owner checks telemetry, pose validity, the flight
    volume, the absolute deadline and operator commands on every tick.
    check_landing(position, velocity) raises if a LAND now could leave the
    protected volume; it applies until the aircraft has settled.
    """

    def __init__(self, handoff, approach, orbit, *, now, check_landing):
        self.handoff = handoff
        self.approach, self.orbit = approach, orbit
        self.entry = approach.duration if approach else 0.
        self.duration = self.entry + orbit.duration
        self.check_landing = check_landing
        self.started = now
        self.settled_since = None
        self.stabilized = False
        check_landing(handoff.airborne_xyz_m, handoff.velocity_xyz_m_s)

    def reference_at(self, phase):
        return self.approach.at(phase) if phase < self.entry else self.orbit.at(phase - self.entry)

    def phase_name(self, phase):
        return "stabilize" if not self.stabilized else "approach" if phase < self.entry else "orbit"

    def stabilize(self, position, yaw, velocity, now):
        """Return True once settled at the handoff pose; raise if it cannot settle in time."""
        self.check_landing(position, velocity)
        ref = self.handoff.reference
        if abs(position[1] - ref.position[1]) > STABILIZE_HEIGHT_M:
            raise RuntimeError("Altitude drift exceeded stabilization bound")
        if abs(_angle_delta(yaw, ref.yaw_deg)) > STABILIZE_YAW_DEG:
            raise RuntimeError("Yaw drift exceeded stabilization bound")
        error = math.hypot(position[0] - ref.position[0], position[2] - ref.position[2])
        if error <= SETTLED_ERROR_M and math.hypot(velocity[0], velocity[2]) <= SETTLED_SPEED_M_S:
            self.settled_since = now if self.settled_since is None else self.settled_since
        else:
            self.settled_since = None
        if (now - self.started >= STABILIZE_MIN_S and self.settled_since is not None
                and now - self.settled_since >= SETTLED_FOR_S):
            self.stabilized = True
        elif now - self.started >= STABILIZE_TIMEOUT_S:
            raise RuntimeError(f"launch_not_stabilized: {100 * error:.1f} cm from the handoff pose "
                               f"after {STABILIZE_TIMEOUT_S:g} s")
        return self.stabilized

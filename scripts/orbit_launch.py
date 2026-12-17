"""Offline candidate for a coherent orbit-controller handoff after takeoff."""

from dataclasses import dataclass
import math

from drone_capture._optitrack_hold import _PoseHold, _continuous, _read_pose
from drone_capture.trajectory import MotionReference
from drone_capture.models import RC
from scripts.handoff_velocity import PoseHistory
from scripts.horizontal_hold_math import (HOLD_S, HARD_RADIUS, HoldSettings,
                                          check_volume as check_lab_volume, horizontal_rc,
                                          projected_touchdown_offset)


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
    validate_airborne. This candidate does not grant permission to dispatch RC.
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

    def prepare(self, snapshot, now, *, horizontal_response, rc_limit):
        """Build the existing controller once, seeded from coherent ascent poses."""
        pose = self.observe(snapshot, now)
        self.validate_airborne(pose.position)
        if pose.position[1] <= self.ground.position[1]:
            raise RuntimeError("No measured rise after takeoff")
        estimate = self.history.estimate(now)
        if (estimate is None or estimate.position_xyz_m != pose.position
                or abs(estimate.age_s - (now - pose.received)) > 1e-9):
            raise RuntimeError("No coherent takeoff velocity estimate")
        reference = MotionReference((self.ground.position[0], pose.position[1], self.ground.position[2]), pose.yaw)
        self.validate_airborne(reference.position)
        controller = _PoseHold(snapshot, target_position=reference.position, nose_axis=self.nose_axis,
                               horizontal_response=horizontal_response, rc_limit=rc_limit,
                               initial_velocity_xyz_m_s=estimate.velocity_xyz_m_s)
        state = OrbitHandoff(reference, pose.position, estimate.velocity_xyz_m_s,
                             pose.position[1] - self.ground.position[1], estimate.samples, estimate.span_s)
        return state, controller


# Reuse the short launch-return experiment's gains and limits. This duration is
# not a guarantee of convergence, and the total flight deadline still applies.
BLEND_S = 1.0


def check_return_segment(position, reference, center, clearance):
    """Reject a straight horizontal return that crosses the exclusion cylinder."""
    ax, az = position[0] - center[0], position[2] - center[1]
    dx, dz = reference[0] - position[0], reference[2] - position[2]
    length2 = dx * dx + dz * dz
    u = min(1., max(0., -(ax * dx + az * dz) / length2)) if length2 else 0.
    if math.hypot(ax + u * dx, az + u * dz) <= clearance:
        raise RuntimeError("Launch return intersects object clearance")


class OrbitStartup:
    """Stationary launch reference followed by a continuous route and RC blend.

    This is pure control math. The owner checks telemetry, pose validity,
    actual flight volume, absolute deadline, and operator commands each tick.
    """

    def __init__(self, handoff, ground, approach, orbit, *, center, clearance):
        self.handoff, self.ground = handoff, ground
        self.approach, self.orbit = approach, orbit
        self.center, self.clearance = center, clearance
        self.entry = approach.duration if approach else 0.
        self.duration = HOLD_S + self.entry + orbit.duration
        self.settings = HoldSettings(baseline_s=0.)
        check_return_segment(handoff.airborne_xyz_m, handoff.reference.position, center, clearance)
        self.guard(handoff.airborne_xyz_m, handoff.reference.yaw_deg, handoff.velocity_xyz_m_s, 0.)

    def reference_at(self, phase):
        if phase <= HOLD_S:
            return self.handoff.reference
        elapsed = phase - HOLD_S
        return self.approach.at(elapsed) if elapsed < self.entry else self.orbit.at(elapsed - self.entry)

    def phase_name(self, phase):
        return "stabilize" if phase < HOLD_S else "approach" if phase < HOLD_S + self.entry else "orbit"

    def guard(self, xyz, yaw, velocity, phase):
        if phase >= HOLD_S + BLEND_S:
            return
        check_lab_volume(xyz, self.ground.position)
        g = self.ground.position
        if projected_touchdown_offset((xyz[0] - g[0], xyz[2] - g[2]), (velocity[0], velocity[2]),
                                      xyz[1] - g[1]) >= HARD_RADIUS:
            raise RuntimeError("Projected drift reaches horizontal laboratory boundary")
        if phase <= HOLD_S:
            ref = self.handoff.reference
            if abs(xyz[1] - ref.position[1]) > .20:
                raise RuntimeError("Altitude drift exceeded laboratory bound")
            if abs((yaw - ref.yaw_deg + 180) % 360 - 180) > 15:
                raise RuntimeError("Yaw drift exceeded laboratory bound")
        check_return_segment(xyz, self.reference_at(phase).position, self.center, self.clearance)

    def command(self, full, pose, velocity, phase):
        if phase >= HOLD_S + BLEND_S:
            return full
        self.guard(pose.position, pose.yaw, velocity, phase)
        ref = self.reference_at(phase)
        error = (ref.position[0] - pose.position[0], ref.position[2] - pose.position[2])
        lr, fb = horizontal_rc(error, (velocity[0], velocity[2]), pose.yaw, self.settings)
        weight = min(1., max(0., (phase - HOLD_S) / BLEND_S))
        return RC(*(round(a + weight * (b - a)) for a, b in zip((lr, fb, 0, 0), full.channels)))

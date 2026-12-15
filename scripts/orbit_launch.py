"""Offline candidate for a coherent orbit-controller handoff after takeoff."""

from dataclasses import dataclass
import math

from drone_capture._optitrack_hold import _PoseHold, _continuous, _read_pose
from drone_capture.trajectory import MotionReference
from scripts.handoff_velocity import PoseHistory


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

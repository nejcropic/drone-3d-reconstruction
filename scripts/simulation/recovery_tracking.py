"""Offline integration of connection recovery, trajectory clock and pose feedback."""

from dataclasses import dataclass
import math

from drone_capture.flight.optitrack_hold import _PoseHold, _continuous, _read_pose
from drone_capture.models import RC
from drone_capture.trajectory import MotionReference
from scripts.simulation.adaptive_progress import AdaptiveProgress
from scripts.simulation.connection_recovery import Action, Decision, RecoveryPolicy


@dataclass(frozen=True)
class TrackingStep:
    decision: Decision
    reference: MotionReference
    command: RC | None
    trajectory_time_s: float

    @property
    def capture_allowed(self):
        return self.decision.action == Action.RUN and self.decision.reason != "recovered"


class RecoveryTracking:
    """Offline control core; observations and reconnect requests are supplied by a caller.

    This class does not own transports or authorize real flight. The caller must
    independently establish SDK health, airborne state and a safe resumption.
    No path-time or capture progress is permitted during recovery.
    """

    def __init__(self, path, *, flight_deadline, in_safe_zone, rc_limit=10, adaptive=False):
        self._path = path
        self._in_safe_zone = in_safe_zone
        self._rc_limit = rc_limit
        self._policy = RecoveryPolicy(flight_deadline=flight_deadline)
        self._controller = None
        self._previous_pose = None
        self._previous_time = None
        self._previous_action = None
        self.phase = 0.0
        self._scale = 1.0
        self._progress = AdaptiveProgress() if adaptive else None
        self._command = RC()

    @property
    def deadline(self):
        return self._policy.deadline

    def abort(self, reason):
        """Latch an external safety stop without advancing the controller."""
        self._controller = None
        target = self._path.at(self.phase)
        return TrackingStep(self._policy.abort(reason), MotionReference(target.position, target.yaw_deg),
                            None, self.phase)

    def step(self, snapshot, *, now, tello_ready, resume_ready,
             optitrack_transport_lost=False, tello_attempt_busy=False):
        if not math.isfinite(now) or (self._previous_time is not None and now < self._previous_time):
            raise ValueError("Invalid control time.")
        dt = 0.0 if self._previous_time is None else now - self._previous_time
        self._previous_time = now
        pose = _read_pose(snapshot, now)
        key = None
        in_zone = None
        if pose is not None:
            key = (pose.body, pose.stream, pose.frame)
            in_zone = self._in_safe_zone(pose) is True
            previous = self._previous_pose
            if previous is not None:
                in_zone = in_zone and _continuous(previous, pose)
                if in_zone and (pose.stream < previous.stream or (pose != previous and
                        (pose.received <= previous.received or
                         (pose.stream == previous.stream and pose.frame <= previous.frame)))):
                    # No derivative or recovery progress from unordered samples.
                    key = None
            if key is not None and in_zone:
                self._previous_pose = pose
        # A long scheduler gap is itself a loss of control readiness.
        decision = self._policy.step(now, pose_key=key, in_zone=in_zone, tello_ready=tello_ready,
                                     resume_ready=resume_ready is True and dt <= 0.1,
                                     optitrack_transport_lost=optitrack_transport_lost,
                                     tello_attempt_busy=tello_attempt_busy)
        if decision.action != Action.RUN:
            self._controller = None
            self._scale = 0.0
            target = self._path.at(self.phase)
            result = TrackingStep(decision, MotionReference(target.position, target.yaw_deg),
                                  RC() if decision.neutral_rc else None, self.phase)
        else:
            if self._controller is None:
                # Drop pre-outage derivative/filter history before using a new pose.
                self._controller = _PoseHold(snapshot, rc_limit=self._rc_limit)
                if self._progress is not None:
                    self._progress = AdaptiveProgress(self.phase)
                    self._command = RC()
            if self._progress is not None:
                reference = self._progress.reference(self._path, now, snapshot, self._command, self._rc_limit)
                self.phase = self._progress.phase
            else:
                if self._previous_action == Action.RUN:
                    self._scale = min(1.0, self._scale + dt / 0.5)
                    self.phase = min(self._path.duration, self.phase + dt * self._scale)
                target = self._path.at(self.phase)
                reference = MotionReference(target.position, target.yaw_deg,
                                            tuple(v * self._scale for v in target.velocity),
                                            target.yaw_rate_deg_s * self._scale)
            self._command = self._controller.step(snapshot, now=now, reference=reference)
            result = TrackingStep(decision, reference, self._command, self.phase)
        self._previous_action = decision.action
        return result

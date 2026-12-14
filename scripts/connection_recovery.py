"""Offline connection-recovery policy. No hardware I/O or flight authorization."""

from dataclasses import dataclass
from enum import StrEnum
import math


class Action(StrEnum):
    RUN = "run"
    HOLD = "hold"
    ABORT = "abort"


@dataclass(frozen=True)
class Decision:
    action: Action
    reason: str
    neutral_rc: bool = False
    reconnect_optitrack: bool = False
    reconnect_tello: bool = False


class RecoveryPolicy:
    """Consume externally validated observations, never perform blocking I/O.

    pose_key is (rigid body, session, frame), only for a fresh valid pose.
    in_zone is evaluated against all existing guards, not just a radius.
    tello_ready requires fresh telemetry and confirmed command/session health.
    resume_ready additionally requires verified airborne state and a safe
    restart of the controller. An abort is terminal, even if links recover.
    """

    def __init__(self, *, flight_deadline, timeout=5.0, max_attempts=3, retry_interval=0.5):
        if (not all(math.isfinite(x) for x in (flight_deadline, timeout, retry_interval))
                or not 0 < timeout <= 5 or retry_interval <= 0
                or type(max_attempts) is not int or not 1 <= max_attempts <= 3):
            raise ValueError("Invalid recovery bounds.")
        self._flight_deadline = flight_deadline
        self._timeout = timeout
        self._max_attempts = max_attempts
        self._retry_interval = retry_interval
        self._last_time = -math.inf
        self._deadline = None
        self._last_pose = None
        self._candidate = None
        self._fresh_count = 0
        self._attempts = 0
        self._last_attempt = -math.inf
        self._optitrack_requested = False
        self._aborted = None

    def _abort(self, reason):
        self._aborted = reason
        return Decision(Action.ABORT, reason)

    def step(self, now, *, pose_key, in_zone, tello_ready, resume_ready,
             optitrack_transport_lost=False, tello_attempt_busy=False):
        if not math.isfinite(now) or now < self._last_time:
            raise ValueError("Recovery clock must be monotonic.")
        self._last_time = now
        if self._aborted is not None:
            return Decision(Action.ABORT, self._aborted)
        if now >= self._flight_deadline:
            return self._abort("flight_deadline")
        if pose_key is not None and in_zone is False:
            return self._abort("outside_safe_zone")
        if self._deadline is not None and now >= self._deadline:
            return self._abort("recovery_timeout")

        pose_ok = pose_key is not None and in_zone is True and not optitrack_transport_lost
        if pose_ok and self._last_pose is not None:
            if pose_key[0] != self._last_pose[0]:
                return self._abort("rigid_body_changed")
            if pose_key[1] < self._last_pose[1] or (
                    pose_key[1] == self._last_pose[1] and pose_key[2] < self._last_pose[2]):
                pose_ok = False
        same_session = self._last_pose is None or pose_key is not None and pose_key[:2] == self._last_pose[:2]
        if self._deadline is None and pose_ok and same_session and tello_ready and resume_ready and not tello_attempt_busy:
            self._last_pose = pose_key
            return Decision(Action.RUN, "healthy")
        if self._deadline is None:
            self._deadline = min(now + self._timeout, self._flight_deadline)

        request_optitrack = optitrack_transport_lost and not self._optitrack_requested
        if request_optitrack:
            self._optitrack_requested = True
        request_tello = False
        if not tello_ready and not tello_attempt_busy and now - self._last_attempt >= self._retry_interval:
            if self._attempts >= self._max_attempts:
                return self._abort("tello_attempts_exhausted")
            self._attempts += 1
            self._last_attempt = now
            request_tello = True

        if not (pose_ok and tello_ready and resume_ready) or tello_attempt_busy:
            self._candidate = None
            self._fresh_count = 0
        elif pose_key == self._last_pose:
            self._candidate = None
            self._fresh_count = 0
        elif pose_key != self._candidate:
            if self._candidate is not None and pose_key[:2] == self._candidate[:2] and pose_key[2] > self._candidate[2]:
                self._fresh_count += 1
            else:
                self._fresh_count = 1
            self._candidate = pose_key
            if self._fresh_count >= 3:
                self._last_pose = pose_key
                self._deadline = None
                self._candidate = None
                self._fresh_count = 0
                self._attempts = 0
                self._last_attempt = -math.inf
                self._optitrack_requested = False
                return Decision(Action.RUN, "recovered")
        return Decision(Action.HOLD, "recovering", neutral_rc=tello_ready and not tello_attempt_busy,
                        reconnect_optitrack=request_optitrack, reconnect_tello=request_tello)

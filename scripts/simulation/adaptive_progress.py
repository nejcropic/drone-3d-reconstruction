"""Experimental time scaling for offline trajectory simulation only."""

import math

from drone_capture.flight.optitrack_hold import _continuous, _read_pose
from drone_capture.trajectory import MotionReference, _angle_delta


class AdaptiveProgress:
    """Slow reference time using measured error and previous RC utilization."""

    def __init__(self, phase=0.0):
        self.phase = phase
        self.scale = 0.0
        self.finished_at = None
        self._last_time = None
        self._last_pose = None
        self._fresh = 0
        self._load = 0.0

    def reference(self, path, now, snapshot, previous_command, limit):
        dt = 0.0 if self._last_time is None else now - self._last_time
        if not math.isfinite(now) or dt < 0:
            raise ValueError("Invalid trajectory clock.")
        self._last_time = now
        pose = _read_pose(snapshot, now)
        if (pose is None or dt > 0.1 or (self._last_pose is not None and
                (not _continuous(self._last_pose, pose) or pose.stream != self._last_pose.stream
                 or pose.frame <= self._last_pose.frame or pose.received <= self._last_pose.received))):
            self._fresh = 0
        else:
            self._fresh += 1
            self._last_pose = pose
        if self._fresh >= 3:
            self.phase = min(path.duration, self.phase + dt * self.scale)
        target = path.at(self.phase)
        if self.phase >= path.duration:
            if self.finished_at is None:
                self.finished_at = now
            self.scale = 0.0
            return target
        # Smooth RC utilization, but stop immediately on tracking loss.
        load = max(map(abs, previous_command.channels)) / limit
        self._load += (load - self._load) * dt / (0.25 + dt)
        if self._fresh < 3:
            self.scale = 0.0
        else:
            error = math.dist(pose.position, target.position)
            yaw_error = abs(_angle_delta(target.yaw_deg, pose.yaw))
            desired = max(0.0, min(1.0, (0.022 - error) / 0.012,
                                  (3.0 - yaw_error) / 2.0, (1.0 - self._load) / 0.25))
            tau = 0.15 if desired < self.scale else 0.8
            self.scale += (desired - self.scale) * dt / (tau + dt)
        return MotionReference(target.position, target.yaw_deg,
                               tuple(v * self.scale for v in target.velocity),
                               target.yaw_rate_deg_s * self.scale)

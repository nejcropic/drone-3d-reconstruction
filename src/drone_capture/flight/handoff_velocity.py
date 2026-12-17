"""Causal velocity initialization from host-stamped OptiTrack observations."""

from collections import deque
from dataclasses import dataclass
import math

import numpy as np


@dataclass(frozen=True)
class Estimate:
    position_xyz_m: tuple
    velocity_xyz_m_s: tuple
    age_s: float
    span_s: float
    samples: int
    residual_rms_m: float


class PoseHistory:
    """Retain one continuous body/session; timestamps use the host monotonic clock."""

    def __init__(self, *, window_s=0.25, min_span_s=0.12, max_gap_s=0.1, max_age_s=0.1):
        if not all(math.isfinite(x) and x > 0 for x in (window_s, min_span_s, max_gap_s, max_age_s)):
            raise ValueError("Invalid time limits")
        if min_span_s > window_s:
            raise ValueError("Minimum span exceeds window")
        self.window_s, self.min_span_s = window_s, min_span_s
        self.max_gap_s, self.max_age_s = max_gap_s, max_age_s
        self._samples = deque(maxlen=256)  # Bound work even with a faulty sender.
        self._identity = None
        self._frame = None

    def add(self, stamp, xyz, *, body, session, frame, valid=True):
        """Duplicate receive timestamps replace the last point, not its time."""
        if not valid or not math.isfinite(stamp):
            self._samples.clear()
            self._identity = self._frame = None
            return
        p = np.asarray(xyz, dtype=float)
        if p.shape != (3,) or not np.isfinite(p).all():
            self._samples.clear()
            self._identity = self._frame = None
            return
        identity = (body, session)
        if self._samples:
            previous = self._samples[-1][0]
            if identity != self._identity or frame <= self._frame or not 0 <= stamp - previous <= self.max_gap_s:
                self._samples.clear()
            elif stamp == previous:
                self._samples.pop()
        self._samples.append((stamp, p.copy()))
        self._identity, self._frame = identity, frame
        while self._samples[0][0] < stamp - self.window_s:
            self._samples.popleft()

    def estimate(self, now):
        if not math.isfinite(now) or len(self._samples) < 3:
            return None
        newest = self._samples[-1][0]
        age = now - newest
        if not 0 <= age <= self.max_age_s:
            return None
        t = np.array([s - newest for s, _ in self._samples])
        span = float(-t[0])
        if span < self.min_span_s:
            return None
        p = np.array([p for _, p in self._samples])
        centered = t - t.mean()
        velocity = centered @ (p - p.mean(axis=0)) / (centered @ centered)
        predicted = p.mean(axis=0) + centered[:, None] * velocity
        residual = float(np.sqrt(np.mean(np.sum((p - predicted) ** 2, axis=1))))
        if not np.isfinite(velocity).all() or not math.isfinite(residual):
            return None
        return Estimate(tuple(p[-1].tolist()), tuple(velocity.tolist()), float(age), span, len(t), residual)

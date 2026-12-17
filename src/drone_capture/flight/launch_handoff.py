"""Launch-relative handoff using the existing horizontal PD math.

The caller must validate the flight phase, telemetry, pose and clearance. This
module owns no hardware and never dispatches RC. Vertical error is diagnostic.
"""

from dataclasses import dataclass
import math
from threading import RLock

from drone_capture.flight.handoff_velocity import PoseHistory
from drone_capture.flight.horizontal_hold_math import (HoldSettings, Velocity, check_volume, horizontal_rc,
                                         projected_touchdown_offset)


@dataclass(frozen=True)
class HandoffState:
    reference_xyz_m: tuple
    airborne_xyz_m: tuple
    velocity_xyz_m_s: tuple
    relative_height_m: float
    estimate_age_s: float
    estimate_span_s: float
    estimate_samples: int
    first_lr_fb: tuple


class LaunchHandoff:
    """Use passive snapshot observations from one expected body and stream.

    Call observe() from the existing pose consumer, not a second NatNet reader.
    prepare() is a one-time calculation after the blocking takeoff returns.
    A missing estimate is explicit, never silently replaced by zero.
    """

    def __init__(self, ground, *, height_m=None, settings=HoldSettings()):
        if height_m is not None and (not math.isfinite(height_m) or height_m <= 0):
            raise ValueError("Invalid launch-relative height")
        if not all(map(math.isfinite, ground.position)):
            raise ValueError("Invalid ground position")
        self.ground = ground
        self.reference = None
        if height_m is not None:
            self.reference = (ground.position[0], ground.position[1] + height_m, ground.position[2])
            check_volume(self.reference, ground.position)
        self.settings = settings
        self._history = PoseHistory()
        self._lock = RLock()
        self._latest = None
        self._latest_snapshot = None
        self._identity_changed = False
        self._start = None
        self._fault = None

    def begin_takeoff(self, stamp):
        """Exclude queued ground observations even when the recorder is behind."""
        with self._lock:
            self._start = stamp
            self._history = PoseHistory()
            self._latest = self._latest_snapshot = None

    def observe(self, snapshot):
        with self._lock:
            m = snapshot.measurement
            if m is None:
                self._history.add(0., (), body=None, session=None, frame=0, valid=False)
                self._latest = None
                self._latest_snapshot = None
                return
            if (m.rigid_body_id, m.session_generation) != (self.ground.body, self.ground.stream):
                self._identity_changed = True
            if self._start is not None and m.received_monotonic_seconds <= self._start:
                return
            valid = (snapshot.state == "valid" and m.tracking_valid and m.reported_tracking_valid
                     and m.position_m is not None and not self._identity_changed)
            if valid and self._start is not None and self._fault is None:
                # Latch transient excursions between SDK polls without stopping the recorder.
                try:
                    check_volume(m.position_m, self.ground.position, ascending=True)
                    if self._latest is not None and math.dist(self._latest.position_m, m.position_m) > 0.15:
                        raise RuntimeError("Discontinuous recorded position")
                except RuntimeError as error:
                    self._fault = str(error)
            self._history.add(m.received_monotonic_seconds, m.position_m if valid else (),
                              body=m.rigid_body_id, session=m.session_generation,
                              frame=m.frame_number, valid=valid)
            self._latest = m if valid else None
            self._latest_snapshot = snapshot if valid else None

    def check_path(self):
        with self._lock:
            if self._fault:
                raise RuntimeError(self._fault)

    def projected_offset(self, now):
        """Projected launch XZ touchdown offset after LAND, or None without an estimate."""
        with self._lock:
            estimate = self._history.estimate(now)
        if estimate is None:
            return None
        p, v, g = estimate.position_xyz_m, estimate.velocity_xyz_m_s, self.ground.position
        return projected_touchdown_offset((p[0] - g[0], p[2] - g[2]), (v[0], v[2]), p[1] - g[1])

    def prepare_control(self, clock, read_pose):
        """Freeze one persisted frame and sample the clock after acquiring the lock."""
        with self._lock:
            now = clock()
            if self._latest_snapshot is None:
                raise RuntimeError("No valid persisted snapshot")
            anchor = read_pose(self._latest_snapshot, now)
            if anchor is None:
                raise RuntimeError("No fresh persisted anchor")
            return anchor, self.prepare(anchor, now)

    def prepare_observed(self, now, read_pose):
        """Use the same persisted snapshot for the pose and its history.

        read_pose(snapshot, now) must be a pure conversion, not hardware I/O.
        The recorder may advance after this diagnostic returns.
        """
        return self.prepare_control(lambda: now, read_pose)[1]

    def prepare(self, anchor, now):
        """Return coherent handoff diagnostics and a seeded existing Velocity filter.

        The anchor must be a validated airborne pose from the same clock/session.
        A recent history may slightly precede it, but never use future samples.
        """
        if (anchor.body, anchor.stream) != (self.ground.body, self.ground.stream):
            raise RuntimeError("Anchor identity changed")
        if anchor.frame <= self.ground.frame or anchor.received <= self.ground.received:
            raise RuntimeError("Anchor is not newer than launch pose")
        if not all(map(math.isfinite, (*anchor.position, anchor.yaw, anchor.received, now))):
            raise RuntimeError("Nonfinite anchor")
        if not 0 <= now - anchor.received <= 0.08:
            raise RuntimeError("Stale or future airborne pose")
        check_volume(anchor.position, self.ground.position)
        with self._lock:
            self.check_path()
            latest = self._latest
            estimate = self._history.estimate(now)
            if (self._identity_changed or latest is None or estimate is None
                    or not 0 <= anchor.received - latest.received_monotonic_seconds <= 0.05
                    or latest.frame_number > anchor.frame
                    or math.dist(anchor.position, estimate.position_xyz_m) > 0.15):
                raise RuntimeError("No coherent pre-handoff velocity estimate")
        xz = (anchor.position[0], anchor.position[2])
        v = (estimate.velocity_xyz_m_s[0], estimate.velocity_xyz_m_s[2])
        reference = self.reference or (self.ground.position[0], anchor.position[1], self.ground.position[2])
        error = (reference[0] - xz[0], reference[2] - xz[1])
        state = HandoffState(reference, tuple(anchor.position), estimate.velocity_xyz_m_s,
                             anchor.position[1] - self.ground.position[1], estimate.age_s,
                             estimate.span_s, estimate.samples, horizontal_rc(error, v, anchor.yaw, self.settings))
        return state, Velocity(last=xz, stamp=anchor.received, value=v)

"""Passive video sampling and offline pose alignment on a shared host clock."""

from bisect import bisect_left
from dataclasses import dataclass
import math
from threading import Event, Lock, Thread
from time import monotonic

import numpy as np

from ..models import OptiTrackMeasurement


@dataclass(frozen=True)
class VideoFrame:
    sequence: int
    observed_at: float
    pixels: np.ndarray


class VideoFrameSampler:
    """Poll an already open RGB reader; never open/close hardware or write files.

    Keep the reader alive until stop() and wait() complete. Only the latest
    copied frame is retained. The timestamp is host observation, not exposure.
    """

    def __init__(self, reader, *, poll_seconds=0.005, clock=None, on_frame=None):
        if not math.isfinite(poll_seconds) or poll_seconds <= 0:
            raise ValueError("Invalid video poll interval.")
        self._reader = reader
        self._on_frame = on_frame
        self._clock = clock or monotonic
        self._interval = poll_seconds
        self._stop = Event()
        self._lock = Lock()
        self._thread = None
        self._latest = None
        self._error = None

    def _run(self):
        try:
            previous = self._reader.frame  # Do not publish a pre-existing cached image.
            sequence = 0
            while not self._stop.is_set():
                frame = self._reader.frame
                observed_at = self._clock()
                if frame is not previous:
                    previous = frame
                    if (isinstance(frame, np.ndarray) and frame.ndim == 3
                            and frame.shape[2] == 3 and frame.size
                            and frame.dtype == np.uint8 and frame.shape != (300, 400, 3)):
                        pixels = frame.copy()
                        pixels.flags.writeable = False
                        sequence += 1
                        observation = VideoFrame(sequence, observed_at, pixels)
                        with self._lock:
                            self._latest = observation
                        if self._on_frame is not None:
                            self._on_frame(observation)
                self._stop.wait(self._interval)
        except Exception as exc:
            with self._lock:
                self._error = exc

    def start(self):
        with self._lock:
            if self._thread is not None or self._stop.is_set():
                raise RuntimeError("Create a new sampler for a new session.")
            worker = Thread(target=self._run, name="video-frame-sampler", daemon=False)
            worker.start()
            self._thread = worker
        return self

    def latest(self, *, after_sequence=0, max_age_seconds=0.1):
        """Return a fresh new frame or None, without waiting for decoding."""
        if not math.isfinite(max_age_seconds) or max_age_seconds <= 0:
            raise ValueError("Invalid frame age limit.")
        with self._lock:
            if self._error is not None:
                raise RuntimeError("Video sampler failed.") from self._error
            frame = self._latest
        if (frame is None or frame.sequence <= after_sequence
                or self._clock() - frame.observed_at > max_age_seconds):
            return None
        return frame

    def stop(self):
        self._stop.set()

    def wait(self, timeout=None):
        with self._lock:
            worker = self._thread
        if worker is None:
            raise RuntimeError("Sampler has not started.")
        worker.join(timeout)
        if worker.is_alive():
            raise TimeoutError("Video sampler still active; keep the reader open.")
        with self._lock:
            if self._error is not None:
                raise RuntimeError("Video sampler failed.") from self._error

    def __enter__(self):
        return self.start()

    def __exit__(self, exc_type, exc, traceback):
        self.stop()
        try:
            self.wait()
        except Exception:
            if exc_type is None:
                raise
        return False


@dataclass(frozen=True)
class SpatialPose:
    position_m: tuple[float, float, float]
    quaternion_xyzw: tuple[float, float, float, float]


@dataclass(frozen=True)
class PoseMatch:
    target_time: float
    pose: SpatialPose
    before_frame: int
    after_frame: int
    bracket_seconds: float


def _unit_quaternion(value):
    q = np.asarray(value, dtype=float)
    if q.shape != (4,) or not np.isfinite(q).all():
        raise ValueError("Invalid quaternion.")
    norm = math.hypot(*q)
    if not math.isfinite(norm) or norm < 1e-9:
        raise ValueError("Invalid quaternion norm.")
    return q / norm


def _spatial(measurement: OptiTrackMeasurement):
    if not (measurement.tracking_valid and measurement.reported_tracking_valid):
        return None
    if measurement.position_m is None or measurement.quaternion_xyzw is None:
        return None
    if not all(map(math.isfinite, measurement.position_m)):
        return None
    try:
        q = _unit_quaternion(measurement.quaternion_xyzw)
    except ValueError:
        return None
    return SpatialPose(measurement.position_m, tuple(q))


def _slerp(a, b, weight):
    a, b = np.asarray(a), np.asarray(b)
    dot = float(a @ b)
    if dot < 0:
        b, dot = -b, -dot
    if dot > 0.9995:
        return tuple(_unit_quaternion(a + weight * (b - a)))
    theta = math.acos(min(1.0, dot))
    return tuple((math.sin((1 - weight) * theta) * a + math.sin(weight * theta) * b) / math.sin(theta))


class PoseTimeline:
    """Interpolate recorded raw poses, preserving invalid samples as barriers.

    All receive/observation times must use the same host monotonic clock.
    relative_delay_seconds = video observation latency minus pose receive latency.
    This calibration is required explicitly; it is not inferred by interpolation.
    An optional source-to-host offset substitutes a mapped source time for
    the quantized receive time; the relative delay must use that same basis.
    """

    def __init__(self, measurements, *, max_gap_seconds=0.05, source_to_host_offset_seconds=None):
        self._samples = tuple(measurements)
        receive = tuple(m.received_monotonic_seconds for m in self._samples)
        if source_to_host_offset_seconds is None:
            self._times = receive
        else:
            # A single source clock can be mapped to host time using an explicit offset.
            if (not math.isfinite(source_to_host_offset_seconds)
                    or not all(map(math.isfinite, receive))
                    or any(b < a for a, b in zip(receive, receive[1:]))
                    or len({(m.rigid_body_id, m.session_generation) for m in self._samples}) != 1
                    or any(m.source_timestamp_seconds is None for m in self._samples)):
                raise ValueError("Source-clock alignment requires one body/session and finite source times.")
            self._times = tuple(m.source_timestamp_seconds + source_to_host_offset_seconds
                                for m in self._samples)
        if (not self._times or not all(map(math.isfinite, self._times))
                or any(b <= a for a, b in zip(self._times, self._times[1:]))):
            raise ValueError("Pose timestamps must be finite and strictly increasing.")
        if not math.isfinite(max_gap_seconds) or max_gap_seconds <= 0:
            raise ValueError("Invalid pose gap limit.")
        self._max_gap = max_gap_seconds

    def match(self, observed_at, *, relative_delay_seconds):
        if not all(map(math.isfinite, (observed_at, relative_delay_seconds))):
            raise ValueError("Invalid frame time or relative delay.")
        target = observed_at - relative_delay_seconds
        if not math.isfinite(target):
            raise ValueError("Invalid corrected timestamp.")
        index = bisect_left(self._times, target)
        # Subtracting the delay may round an exact sample just across a
        # boundary. Allow only floating point resolution, not a time window.
        resolution = 2 * math.ulp(target)
        for i in (index, index - 1):
            if 0 <= i < len(self._times) and abs(self._times[i] - target) <= resolution:
                sample = self._samples[i]
                pose = _spatial(sample)
                return PoseMatch(target, pose, sample.frame_number, sample.frame_number, 0.0) if pose else None
        if index == 0 or index == len(self._times):
            return None  # No extrapolation.
        a, b = self._samples[index - 1:index + 1]
        gap = self._times[index] - self._times[index - 1]
        if (gap > self._max_gap + resolution or a.rigid_body_id != b.rigid_body_id
                or a.session_generation != b.session_generation or b.frame_number <= a.frame_number):
            return None
        pa, pb = _spatial(a), _spatial(b)
        if pa is None or pb is None:
            return None
        weight = (target - self._times[index - 1]) / gap
        position = tuple(x + weight * (y - x) for x, y in zip(pa.position_m, pb.position_m))
        pose = SpatialPose(position, _slerp(pa.quaternion_xyzw, pb.quaternion_xyzw, weight))
        return PoseMatch(target, pose, a.frame_number, b.frame_number, gap)


def camera_pose(body_pose: SpatialPose, *, translation_body_m, quaternion_body_from_camera_xyzw):
    """Compose T_world_body @ T_body_camera; output is camera-to-world (xyzw)."""
    t = np.asarray(translation_body_m, dtype=float)
    p = np.asarray(body_pose.position_m, dtype=float)
    if t.shape != (3,) or p.shape != (3,) or not np.isfinite(t).all() or not np.isfinite(p).all():
        raise ValueError("Invalid camera translation or body position.")
    q = _unit_quaternion(body_pose.quaternion_xyzw)
    r = _unit_quaternion(quaternion_body_from_camera_xyzw)
    v, w = q[:3], q[3]
    rotated = t + 2 * np.cross(v, np.cross(v, t) + w * t)
    orientation = np.r_[w * r[:3] + r[3] * v + np.cross(v, r[:3]), w * r[3] - v @ r[:3]]
    return SpatialPose(tuple(p + rotated), tuple(_unit_quaternion(orientation)))

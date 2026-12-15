"""Bounded passive recorder for offline recovery tracking experiments."""

from contextlib import ExitStack
import csv
from dataclasses import asdict, fields
import json
import math
from queue import Empty, Full, Queue
from threading import Event, Thread
from time import monotonic

import cv2

from drone_capture.analysis.statistics import image_indicators
from drone_capture.capture.video_sync import PoseTimeline
from drone_capture.models import OptiTrackMeasurement
from drone_capture.trajectory import _angle_delta


class VideoSession:
    """Enter before control starts and drain only after the command owner stops."""

    def __init__(self, output, views, calibration, *, clock=monotonic, center_xz_m=None):
        self.clock = clock
        self.output = output
        self.views = views
        self.calibration = calibration
        self.jobs = Queue(maxsize=4)
        self.done = Event()
        self.worker = Thread(target=self._write, name="capture-writer")
        self.error = None
        self.sequence = self.skipped = self.rejected = 0
        self.latencies = []
        self.saved = set()
        self.center = center_xz_m
        self.ready = Event()
        self.processed = Event()

    def __enter__(self):
        self.output.mkdir(parents=True, exist_ok=False)
        (self.output / "images").mkdir()
        (self.output / "calibration.json").write_text(
            json.dumps(self.calibration, indent=2, allow_nan=False), encoding="utf-8")
        self.worker.start()
        try:
            self.ready.wait()
            if self.error:
                raise RuntimeError("Capture writer failed") from self.error
        except BaseException:
            self.done.set()
            self.worker.join()
            raise
        return self

    def submit(self, samples, step, sampler, now):
        """One producer. Fail closed on log overflow instead of losing safety history."""
        if self.error:
            raise RuntimeError("Capture writer failed") from self.error
        frame = sampler.latest(after_sequence=self.sequence)
        self.submit_frame(samples, step, frame, now)

    def submit_frame(self, samples, step, frame, now):
        """Queue an already sampled frame, including a virtual camera observation."""
        if self.error:
            raise RuntimeError("Capture writer failed") from self.error
        if frame is not None:
            self.skipped += frame.sequence - self.sequence - 1
            self.sequence = frame.sequence
        try:
            self.processed.clear()
            self.jobs.put_nowait((samples, step, frame, now))
        except Full as exc:
            raise RuntimeError("Capture queue full") from exc

    def __exit__(self, kind, exc, tb):
        self.done.set()
        self.worker.join()
        if self.error:
            if exc is None:
                raise RuntimeError("Capture writer failed") from self.error
            exc.add_note(f"Capture writer failed: {self.error}")

    def _write(self):
        try:
            with ExitStack() as stack:
                def table(name, columns):
                    stream = stack.enter_context((self.output / name).open("x", newline="", encoding="utf-8"))
                    writer = csv.writer(stream)
                    writer.writerow(columns.split())
                    return writer

                raw = table("poses.csv", " ".join(f.name for f in fields(OptiTrackMeasurement)))
                flight = table("control.csv", "time trajectory_time_s action reason capture_allowed lr fb ud yaw")
                frames = table("frames.csv", "filename observed_monotonic_seconds")
                observations = table("observations.csv", "sequence observed_monotonic_seconds accepted")
                metadata = table("capture_metadata.csv",
                                 "filename view_index sequence observed_monotonic_seconds trajectory_time_s "
                                 "planned_time_s error_m error_deg contrast edge_response latency_ms synthetic "
                                 "circle_elapsed_s write_success actual_orbit_progress_deg")
                previous = None
                self.ready.set()
                while not self.done.is_set() or not self.jobs.empty():
                    try:
                        samples, step, frame, now = self.jobs.get(timeout=0.05)
                    except Empty:
                        continue
                    for sample in samples:
                        row = asdict(sample)
                        raw.writerow(int(v) if isinstance(v, bool) else v for v in row.values())
                    flight.writerow((now, step.trajectory_time_s, step.decision.action, step.decision.reason,
                                     step.capture_allowed, *(step.command.channels if step.command else ("",) * 4)))
                    if frame is not None:
                        accepted = bool(previous and samples and step.capture_allowed and self._capture(
                            previous, samples, step, frame, frames, metadata))
                        self.rejected += not accepted
                        observations.writerow((frame.sequence, frame.observed_at, accepted))
                    previous = (samples[-1], step.trajectory_time_s) if step.capture_allowed and samples else None
                    self.processed.set()
        except Exception as exc:
            self.error = exc
            self.ready.set()
            self.processed.set()

    def _capture(self, previous, samples, step, frame, frames, metadata):
        start, phase = previous
        end = samples[-1]
        if (not 0 <= self.clock() - frame.observed_at <= 0.1
                or frame.observed_at <= start.received_monotonic_seconds
                or start.session_generation != end.session_generation or start.rigid_body_id != end.rigid_body_id
                or frame.observed_at > end.received_monotonic_seconds):
            return False
        match = PoseTimeline((start, *samples)).match(
            frame.observed_at, relative_delay_seconds=self.calibration["relative_delay_seconds"])
        if match is None:
            return False
        fraction = ((match.target_time - start.received_monotonic_seconds)
                    / (end.received_monotonic_seconds - start.received_monotonic_seconds))
        phase += fraction * (step.trajectory_time_s - phase)
        x, y, z, w = match.pose.quaternion_xyzw
        yaw = math.degrees(math.atan2(2 * (w * y - x * z), 1 - 2 * (y * y + z * z)))
        for index, (planned, point) in enumerate(self.views, 1):
            if index in self.saved or abs(phase - planned) > 0.20:
                continue
            distance = math.dist(match.pose.position_m, (point.x_m, point.y_m, point.z_m))
            angle = abs(_angle_delta(point.yaw_deg, yaw))
            if distance > 0.02 or angle > 3:
                continue
            quality = image_indicators(frame.pixels)
            if quality.contrast < 10 or quality.edge_response < 1:
                return False
            name = f"view_{index:04d}.png"
            path = self.output / "images" / name
            temp = self.output / (name + ".tmp")
            ok, encoded = cv2.imencode(".png", cv2.cvtColor(frame.pixels, cv2.COLOR_RGB2BGR),
                                       [cv2.IMWRITE_PNG_COMPRESSION, 0])
            if not ok:
                raise OSError("PNG encoding failed")
            temp.write_bytes(encoded)
            temp.replace(path)
            latency = (self.clock() - frame.observed_at) * 1000
            frames.writerow((name, frame.observed_at))
            azimuth = None
            if self.center is not None:
                px, _, pz = match.pose.position_m
                azimuth = math.degrees(math.atan2(pz - self.center[1], px - self.center[0])) % 360
            metadata.writerow((f"images/{name}", index, frame.sequence, frame.observed_at, phase, planned,
                               distance, angle, quality.contrast, quality.edge_response, latency,
                               self.calibration.get("synthetic"),
                               end.received_monotonic_seconds, True, azimuth))
            self.latencies.append(latency)
            self.saved.add(index)
            return True
        return False

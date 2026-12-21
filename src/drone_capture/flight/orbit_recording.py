"""Continuous physical recording. Only enqueue immutable observations during control."""

import csv
from collections import deque
from contextlib import ExitStack
from queue import Empty, Full, Queue
from threading import Event, Thread
from time import monotonic

import cv2
import numpy as np

from drone_capture.hardware.optitrack import OptiTrackTimeout
from drone_capture.storage.optitrack import append_optitrack_measurement, open_optitrack_csv

SDK_STATE_KEYS = ("pitch", "roll", "yaw", "vgx", "vgy", "vgz", "agx", "agy", "agz", "tof", "h", "baro")
TABLES = {
    "events": "time event detail",
    "rc": "started completed status lr fb ud yaw",
    "flight": "time elapsed phase trajectory_time_s tracking_valid pose_age x y z yaw x_ref y_ref z_ref "
    "yaw_ref position_error_m yaw_error_deg battery_percent sdk_fresh sdk_age_s optitrack_state speed_scale action",
    "frames": "sequence filename observed_monotonic_seconds",
    "sdk_state": "polled " + " ".join(SDK_STATE_KEYS),
}


class OrbitRecording:
    def __init__(self, output, tracker):
        self.output = output
        self.tracker = tracker
        self.frames = Queue(maxsize=12)
        self.logs = Queue(maxsize=4096)
        self.done = Event()
        self.errors = {}
        self.observed = self.saved = self.queue_drops = self.write_failures = 0
        self.log_drops = self.pose_overruns = self.pose_count = 0
        self.last_saved = None
        self.last_state = None
        self.sharpness = deque(maxlen=90)  # last 3 s, judged against the same scene
        self.workers = []

    def __enter__(self):
        (self.output / "frames").mkdir()
        self.stack = ExitStack()
        try:
            self.tables = {}
            for name, columns in TABLES.items():
                stream = self.stack.enter_context(
                    (self.output / f"{name}.csv").open("x", encoding="utf-8", newline="", buffering=1)
                )
                self.tables[name] = csv.writer(stream)
                self.tables[name].writerow(columns.split())
            self.pose_csv = self.stack.enter_context(open_optitrack_csv(self.output / "poses.csv"))
            for task in (self._write_poses, self._write_frames, self._write_logs):
                worker = Thread(target=self._run, args=(task,), name=f"orbit{task.__name__}")
                worker.start()
                self.workers.append(worker)
        except BaseException:
            self.close()
            raise
        return self

    def _run(self, task):
        try:
            task()
        except Exception as exc:  # noqa: BLE001 - report worker failures without interrupting flight
            self.errors[task.__name__] = repr(exc)

    def close(self):
        self.done.set()
        for worker in self.workers:
            worker.join()
        try:
            self.stack.close()
        except OSError as error:
            self.errors["close"] = repr(error)

    def __exit__(self, *exc):
        self.close()

    def log(self, table, *row):
        try:
            self.logs.put_nowait((table, row))
        except Full:
            self.log_drops += 1

    def event(self, name, detail=""):
        self.log("events", monotonic(), name, detail)

    def sdk_state(self, status):
        """Log each new SDK state packet: onboard velocity and attitude against OptiTrack."""
        if status.state is not None and status.state is not self.last_state:
            self.last_state = status.state
            self.log("sdk_state", monotonic(), *(status.state.get(k) for k in SDK_STATE_KEYS))

    def dispatched(self, command, status, started, completed):
        self.log("rc", started, completed, status, *command.channels)

    def observe(self, frame):
        self.observed = frame.sequence
        try:
            self.frames.put_nowait(frame)
        except Full:
            self.queue_drops += 1

    @property
    def relative_sharpness(self):
        """Sharpness of the newest frames against the best recent ones, or None without enough frames."""
        values = list(self.sharpness)
        return None if len(values) < 30 else float(np.median(values[-5:]) / max(np.percentile(values, 75), 1e-9))

    def _drain(self, queue):
        while not self.done.is_set() or not queue.empty():
            try:
                yield queue.get(timeout=0.05)
            except Empty:
                continue

    def _write_logs(self):
        for table, row in self._drain(self.logs):
            self.tables[table].writerow(row)

    def _write_poses(self):
        while not self.done.is_set():
            try:
                snapshot = self.tracker.wait_for_new_measurement(timeout=0.1)
            except OptiTrackTimeout:
                continue
            except BufferError:
                self.pose_overruns += 1
                continue
            append_optitrack_measurement(*self.pose_csv, snapshot.measurement, snapshot)
            self.pose_count += 1

    def _write_frames(self):
        for frame in self._drain(self.frames):
            name = f"{frame.sequence:08d}.jpg"
            path = self.output / "frames" / name
            try:
                ok, data = cv2.imencode(
                    ".jpg", cv2.cvtColor(frame.pixels, cv2.COLOR_RGB2BGR), [cv2.IMWRITE_JPEG_QUALITY, 95]
                )
                if not ok:
                    raise OSError("JPEG encoding failed")
                temp = path.with_suffix(".tmp")
                temp.write_bytes(data)
                temp.replace(path)
                self.tables["frames"].writerow((frame.sequence, name, frame.observed_at))
                self.saved += 1
                self.last_saved = frame.observed_at
                gray = cv2.cvtColor(frame.pixels, cv2.COLOR_RGB2GRAY)
                self.sharpness.append(float(cv2.Laplacian(gray, cv2.CV_32F).var()))
            except (OSError, cv2.error, csv.Error) as exc:
                self.write_failures += 1
                self.errors["frame"] = repr(exc)

    def summary(self):
        return {
            "observed_frames": self.observed,
            "saved_frames": self.saved,
            "recording_available": self.saved > 0,
            "dropped_frames": self.observed - self.saved,
            "queue_drops": self.queue_drops,
            "frame_write_failures": self.write_failures,
            "log_drops": self.log_drops,
            "pose_overruns": self.pose_overruns,
            "raw_poses": self.pose_count,
            "recording_errors": self.errors,
        }

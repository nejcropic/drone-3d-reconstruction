"""Passive calibration logging with a separate SDK call timeline."""

from contextlib import contextmanager
import csv
import math
from pathlib import Path
from threading import Event, Thread
from time import monotonic

from ..models import OptiTrackSampleState
from .optitrack import append_optitrack_measurement, open_optitrack_csv, write_optitrack_metadata

COMMAND_FIELDS = ("dispatch_monotonic_seconds", "completed_monotonic_seconds",
                  "rc_lr", "rc_fb", "rc_ud", "rc_yaw", "rc_dispatch")


def _continuous_sample(previous, current):
    dt = current.received_monotonic_seconds - previous.received_monotonic_seconds
    return (0 <= dt <= 0.1 and current.rigid_body_id == previous.rigid_body_id
            and current.session_generation == previous.session_generation
            and current.frame_number > previous.frame_number)


class _CalibrationRecorder:
    def __init__(self, tracker, writer, stream, max_commands, on_pose=None):
        self._tracker = tracker
        self._on_pose = on_pose
        self._writer, self._stream = writer, stream
        self._max_commands = max_commands
        self._stop = Event()
        self._ready = Event()
        self._error = None
        self._commands = []
        self._started = monotonic()
        self._last_written = None
        self._cutoff = None
        self.pose_count = self.invalid_count = self.timeout_count = 0
        self._thread = Thread(target=self._record_poses, name="calibration-poses")

    def _record_poses(self):
        previous = None
        try:
            while True:
                try:
                    snapshot = self._tracker.wait_for_new_measurement(timeout=0.1)
                except TimeoutError:
                    if self._stop.is_set():
                        break
                    self.timeout_count += 1
                    continue
                measurement = snapshot.measurement
                if measurement is None:
                    raise RuntimeError("Recorder received a snapshot without a measurement.")
                if self._cutoff is not None and measurement.received_monotonic_seconds > self._cutoff:
                    break
                if measurement.received_monotonic_seconds < self._started:
                    continue  # Discard queued frames from before this recording.
                if (snapshot.state != OptiTrackSampleState.VALID or not measurement.tracking_valid
                        or not measurement.reported_tracking_valid
                        or (previous is not None and not _continuous_sample(previous, measurement))):
                    self.invalid_count += 1
                append_optitrack_measurement(self._writer, self._stream, measurement, snapshot)
                previous = measurement
                self._last_written = measurement.received_monotonic_seconds
                self.pose_count += 1
                if self._on_pose is not None:
                    self._on_pose(snapshot)
                self._ready.set()
        except Exception as exc:
            self._error = exc
            self._ready.set()

    def wait_until_ready(self):
        """Verify that the worker has persisted a new sample before takeoff."""
        if not self._ready.wait(0.1):
            raise TimeoutError("Calibration recorder has no new pose.")
        self.check_continuity()

    def check_continuity(self):
        """Fail closed even when the worker is blocked in a disk write."""
        self.check()
        written = self._last_written
        if written is None or not 0 <= monotonic() - written <= 0.1:
            raise TimeoutError("No recent persisted calibration pose.")
        if self.invalid_count or self.timeout_count:
            raise TimeoutError("Calibration recording lost tracking continuity.")

    def check(self):
        if self._error is not None:
            raise RuntimeError("Calibration pose recording failed.") from self._error

    def on_dispatch(self, command, status, started, completed):
        """Record actual SDK call boundaries in memory; no disk I/O here."""
        if self._stop.is_set():
            raise RuntimeError("Calibration recording is closed.")
        if (status not in ("completed", "failed") or not all(map(math.isfinite, (started, completed)))
                or completed < started or started < self._started
                or (self._commands and (started <= self._commands[-1][0]
                                        or started < self._commands[-1][1]))):
            raise ValueError("Invalid SDK call timeline.")
        if len(self._commands) >= self._max_commands:
            raise BufferError("Calibration command buffer exhausted.")
        self._commands.append((started, completed, *command.channels, status))
        self.check()


@contextmanager
def record_calibration(tracker, output, *, max_commands=200, on_pose=None):
    """Record one short trial from an already connected, exclusively drained tracker.

    Own no hardware; enter before RC calls, exit after flight cleanup. The
    recorder cannot guarantee delivery, exposure times, or physical landing.
    Optional on_pose receives persisted snapshots on the recorder thread; it
    must be bounded and must not perform hardware I/O. Exceptions follow the
    existing recorder failure path.
    """
    if on_pose is not None and not callable(on_pose):
        raise TypeError("on_pose must be callable.")
    if type(max_commands) is not int or not 1 <= max_commands <= 4096:
        raise ValueError("Invalid command buffer size.")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    metadata_path = output / "recording.json"
    write_optitrack_metadata(metadata_path, {"status": "started", "clock": "host_monotonic"})
    with open_optitrack_csv(output / "measurements.csv") as (writer, stream), \
            (output / "commands.csv").open("x", newline="", encoding="utf-8") as command_file:
        commands = csv.writer(command_file)
        commands.writerow(COMMAND_FIELDS)
        command_file.flush()
        recorder = _CalibrationRecorder(tracker, writer, stream, max_commands, on_pose)
        recorder._thread.start()
        primary = None
        try:
            yield recorder
        except BaseException as exc:
            primary = exc
            raise
        finally:
            recorder._cutoff = monotonic()
            recorder._stop.set()
            recorder._thread.join()
            try:
                commands.writerows(recorder._commands)
                command_file.flush()
                failed = sum(row[-1] == "failed" for row in recorder._commands)
                status = ("failed" if primary is not None or recorder._error is not None else
                          "review_required" if (recorder.invalid_count or recorder.timeout_count or failed
                                                or not recorder.pose_count or not recorder._commands)
                          else "recorded")
                write_optitrack_metadata(metadata_path, dict(
                    status=status, clock="host_monotonic", pose_count=recorder.pose_count,
                    invalid_count=recorder.invalid_count, timeout_count=recorder.timeout_count,
                    command_count=len(recorder._commands), failed_calls=failed,
                    error=str(primary or recorder._error) if (primary or recorder._error) else None,
                    command_basis="SDK call start/end; not delivery acknowledgement"))
                recorder.check()
            except BaseException as cleanup:
                if primary is None:
                    raise
                primary.add_note(f"Calibration recording cleanup failed: {cleanup}")

import csv
import json
from queue import Empty, Queue
from time import monotonic, sleep

import pytest

from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot, RC
from drone_capture.storage.calibration import record_calibration


class Tracker:
    def __init__(self):
        self.queue = Queue()

    def wait_for_new_measurement(self, timeout):
        try:
            result = self.queue.get(timeout=timeout)
        except Empty:
            raise TimeoutError from None
        if isinstance(result, Exception):
            raise result
        return result

    def push(self, frame, *, valid=True, received=None):
        now = monotonic() if received is None else received
        m = OptiTrackMeasurement(15, frame, 0., 1., 0., 0., 0., 0., 1.,
                                valid, valid, frame / 120, now, 0)
        self.queue.put(OptiTrackSnapshot(OptiTrackSampleState.VALID if valid else
                        OptiTrackSampleState.TRACKING_INVALID, m, 0., frame))


def wait_for(predicate):
    deadline = monotonic() + 2
    while monotonic() < deadline:
        if predicate():
            return
        sleep(.001)
    pytest.fail("Recorder did not respond")


def read(path):
    with path.open() as stream:
        return list(csv.DictReader(stream))


def test_records_separate_timelines_and_discards_old_frames(tmp_path):
    tracker = Tracker()
    tracker.push(1, received=monotonic()-1)
    output = tmp_path / "trial"
    with record_calibration(tracker, output) as recorder:
        for frame in range(2, 12):
            tracker.push(frame)
        now = monotonic()
        recorder.on_dispatch(RC(), "completed", now, now + .001)
        recorder.on_dispatch(RC(2), "completed", now + .05, now + .051)
        wait_for(lambda: recorder.pose_count == 10)
        assert read(output / "commands.csv") == []  # No synchronous disk writes.
    poses, commands = read(output / "measurements.csv"), read(output / "commands.csv")
    assert [int(r["frame_number"]) for r in poses] == list(range(2, 12))
    assert len(commands) == 2 and commands[1]["rc_lr"] == "2"
    assert float(commands[1]["dispatch_monotonic_seconds"]) == now + .05
    assert json.loads((output / "recording.json").read_text())["status"] == "recorded"


def test_invalid_pose_and_failed_command_mark_review(tmp_path):
    tracker = Tracker()
    output = tmp_path / "trial"
    with record_calibration(tracker, output) as recorder:
        tracker.push(1, valid=False)
        now = monotonic()
        recorder.on_dispatch(RC(), "failed", now, now)
        wait_for(lambda: recorder.pose_count == 1)
    meta = json.loads((output / "recording.json").read_text())
    assert meta["status"] == "review_required" and meta["invalid_count"] == meta["failed_calls"] == 1
    assert read(output / "measurements.csv")[0]["tracking_valid"] == "0"


def test_worker_error_preserves_commands(tmp_path):
    tracker = Tracker()
    output = tmp_path / "trial"
    with pytest.raises(RuntimeError, match="pose recording failed"):
        with record_calibration(tracker, output) as recorder:
            now = monotonic()
            recorder.on_dispatch(RC(), "completed", now, now)
            tracker.queue.put(BufferError("NatNet overrun"))
            wait_for(lambda: recorder._error is not None)
    assert len(read(output / "commands.csv")) == 1
    meta = json.loads((output / "recording.json").read_text())
    assert meta["status"] == "failed" and "overrun" in meta["error"]


def test_primary_error_survives_and_partial_data_preserved(tmp_path):
    output = tmp_path / "trial"
    with pytest.raises(ValueError, match="primary"):
        with record_calibration(Tracker(), output) as recorder:
            now = monotonic()
            recorder.on_dispatch(RC(), "completed", now, now)
            raise ValueError("primary")
    assert len(read(output / "commands.csv")) == 1
    assert json.loads((output / "recording.json").read_text())["status"] == "failed"


def test_bound_and_no_overwrite(tmp_path):
    output = tmp_path / "trial"
    with pytest.raises(BufferError):
        with record_calibration(Tracker(), output, max_commands=1) as recorder:
            now = monotonic()
            recorder.on_dispatch(RC(), "completed", now, now)
            recorder.on_dispatch(RC(), "completed", now+.05, now+.05)
    assert len(read(output / "commands.csv")) == 1
    with pytest.raises(FileExistsError):
        with record_calibration(Tracker(), output):
            pass


def test_timeout_is_visible(tmp_path):
    output = tmp_path / "trial"
    with record_calibration(Tracker(), output) as recorder:
        wait_for(lambda: recorder.timeout_count > 0)
    assert json.loads((output / "recording.json").read_text())["status"] == "review_required"


def test_preflight_cannot_use_an_old_queued_pose(tmp_path):
    tracker = Tracker()
    tracker.push(1, received=monotonic()-1)
    with pytest.raises(TimeoutError), record_calibration(tracker, tmp_path / "trial") as recorder:
        recorder.wait_until_ready()


def test_overlapping_calls_and_repeated_frame(tmp_path):
    tracker = Tracker()
    with record_calibration(tracker, tmp_path / "trial") as recorder:
        tracker.push(1)
        recorder.wait_until_ready()
        tracker.push(1)
        wait_for(lambda: recorder.invalid_count == 1)
        now = monotonic()
        recorder.on_dispatch(RC(), "completed", now, now + .06)
        with pytest.raises(ValueError):
            recorder.on_dispatch(RC(2), "completed", now + .05, now + .055)


def test_stalled_writer_blocks_trial_even_without_worker_exception(monkeypatch, tmp_path):
    from drone_capture.storage import calibration

    tracker = Tracker()
    now = monotonic()
    monkeypatch.setattr(calibration, "monotonic", lambda: now)
    with record_calibration(tracker, tmp_path / "trial") as recorder:
        tracker.push(1, received=now)
        recorder.wait_until_ready()
        now += .11
        with pytest.raises(TimeoutError, match="persisted"):
            recorder.check_continuity()

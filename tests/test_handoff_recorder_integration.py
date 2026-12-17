import csv
import json
from queue import Empty, Queue
from threading import Event
from time import monotonic, sleep
from types import SimpleNamespace

import pytest

from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
from drone_capture.storage.calibration import record_calibration
from drone_capture.flight.launch_handoff import LaunchHandoff


class Tracker:
    def __init__(self):
        self.queue = Queue()
        self.consumer = set()

    def wait_for_new_measurement(self, timeout):
        from threading import get_ident
        self.consumer.add(get_ident())
        try:
            return self.queue.get(timeout=timeout)
        except Empty:
            raise TimeoutError from None

    def push(self, frame, stamp, xyz, *, valid=True, session=1):
        m = OptiTrackMeasurement(15, frame, *xyz, 0., 0., 0., 1., valid, valid,
                                frame / 120, stamp, session)
        self.queue.put(OptiTrackSnapshot(OptiTrackSampleState.VALID if valid else
                                       OptiTrackSampleState.TRACKING_INVALID, m, 0., frame))


def anchor(snapshot, now):
    m = snapshot.measurement
    if not 0 <= now - m.received_monotonic_seconds <= 0.08:
        return None
    return SimpleNamespace(position=m.position_m, body=m.rigid_body_id, stream=m.session_generation,
                           received=m.received_monotonic_seconds, frame=m.frame_number, yaw=0.)


def wait_for(predicate):
    end = monotonic() + 2
    while monotonic() < end:
        if predicate():
            return
        sleep(.001)
    pytest.fail('Recorder did not respond')


def test_persisted_history_during_blocking_handoff(monkeypatch, tmp_path):
    from drone_capture.storage import calibration

    # Deterministic host time; synthetic observations, real recorder thread and CSV.
    clock = [10.]
    monkeypatch.setattr(calibration, 'monotonic', lambda: clock[0])
    tracker = Tracker()
    output = tmp_path / 'trial'
    ground = SimpleNamespace(position=(1., .9, 2.), body=15, stream=1, received=10., frame=1)
    h = LaunchHandoff(ground, height_m=.8)
    observed = Event()

    def on_pose(snapshot):
        h.observe(snapshot)
        if snapshot.measurement.frame_number == 42:
            observed.set()

    with record_calibration(tracker, output, on_pose=on_pose) as recorder:
        def fake_blocking_takeoff():
            # This producer represents the passive sensor stream, not another queue reader.
            for i in range(41):
                t = 10.1 + i * .008
                tracker.push(i+2, t, (1.25 + .1 * (t - 10.42), 1.7, 2.))
            assert observed.wait(1)

        fake_blocking_takeoff()
        clock[0] = 10.43
        wait_for(lambda: recorder.pose_count == 41)
        recorder.check_continuity()
        state, velocity = h.prepare_observed(clock[0], anchor)
        assert state.reference_xyz_m == pytest.approx((1., 1.7, 2.))
        assert state.airborne_xyz_m == pytest.approx((1.25, 1.7, 2.))
        assert state.velocity_xyz_m_s == pytest.approx((.1, 0., 0.))
        assert state.first_lr_fb == (0, -4)
        assert velocity.value == pytest.approx((.1, 0.))
        assert len(tracker.consumer) == 1
        with (output / 'measurements.csv').open() as stream:
            assert len(list(csv.DictReader(stream))) == 41
    assert not recorder._thread.is_alive()


def test_callback_failure_uses_existing_recorder_error(tmp_path):
    tracker = Tracker()
    output = tmp_path / 'trial'

    def on_pose(_):
        raise ValueError('observer failure')

    with pytest.raises(RuntimeError, match='pose recording failed'):
        with record_calibration(tracker, output, on_pose=on_pose) as recorder:
            tracker.push(1, monotonic(), (1., 1., 2.))
            wait_for(lambda: recorder._error is not None)
    metadata = json.loads((output / 'recording.json').read_text())
    assert metadata['status'] == 'failed'
    assert metadata['pose_count'] == 1
    with (output / 'measurements.csv').open() as stream:
        assert len(list(csv.DictReader(stream))) == 1


def test_invalid_callback_and_stale_anchor(tmp_path):
    tracker = Tracker()
    with pytest.raises(TypeError, match='callable'):
        with record_calibration(tracker, tmp_path / 'unused', on_pose=42):
            pass
    assert not (tmp_path / 'unused').exists()
    ground = SimpleNamespace(position=(1., .9, 2.), body=15, stream=1, received=0., frame=1)
    h = LaunchHandoff(ground, height_m=.8)
    with pytest.raises(RuntimeError, match='No valid persisted'):
        h.prepare_observed(1., anchor)
    tracker.push(2, 1., (1., 1.7, 2.))
    h.observe(tracker.queue.get_nowait())
    with pytest.raises(RuntimeError, match='No fresh persisted'):
        h.prepare_observed(1.2, anchor)

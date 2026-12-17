import pytest

from drone_capture.hardware._sdk import _SdkDriver
from drone_capture.models import RC


class Clock:
    now = 0.

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now += seconds


class Backend:
    def __init__(self, clock, fail=False):
        self.clock = clock
        self.fail = fail
        self.events = []

    def connect(self, **kwargs):
        pass

    def query_battery(self):
        return 80

    def get_current_state(self):
        return {}

    def takeoff(self):
        self.events.append("takeoff")

    def land(self):
        self.events.append("land")

    def end(self):
        self.events.append("end")

    def send_rc_control(self, *channels):
        self.events.append(channels)
        self.clock.sleep(.002)
        if self.fail and any(channels):
            raise OSError("send failure")


def driver(fail=False):
    clock = Clock()
    backend = Backend(clock, fail)
    return _SdkDriver(backend_factory=lambda host: backend, clock=clock.monotonic, sleep=clock.sleep), backend


def test_timed_calls_report_actual_boundaries_and_keep_old_callback():
    sdk, backend = driver()
    rows, old = [], []
    commands = iter((RC(), RC(2), None))
    with sdk, sdk.flight():
        sdk.rc_feedback(lambda: next(commands), on_dispatch=lambda *args: old.append(args),
                        on_dispatch_timed=lambda *args: rows.append(args))
    assert [r[:2] for r in rows] == [(RC(), "completed"), (RC(2), "completed")]
    assert [r[:2] for r in rows] == old
    assert [r[2] for r in rows] == pytest.approx([0., .05])
    assert [r[3] for r in rows] == pytest.approx([.002, .052])
    assert backend.events[-4:] == [RC().channels, RC().channels, "land", "end"]


def test_precise_slots_are_independent_of_coarse_host_clock():
    sdk, backend = driver()
    clock = backend.clock
    sdk._clock = lambda: 100 + int(clock.now * 64) / 64
    samples, calls = [], []

    def sample():
        samples.append(clock.now)
        return RC(1) if len(samples) <= 60 else None

    with sdk, sdk.flight():
        sdk.rc_feedback(sample, flight_deadline=104, on_dispatch_timed=lambda *row: calls.append(row))
    assert samples == pytest.approx([i / 20 for i in range(61)])
    assert calls[0][2] == 100
    assert calls[-1][2] == 100 + int(2.95 * 64) / 64


def test_absolute_flight_deadline_still_checked_after_sample():
    sdk, backend = driver()
    sdk._clock = lambda: 100 + backend.clock.now

    def sample():
        backend.clock.sleep(0.012)
        return RC(1)

    with pytest.raises(TimeoutError, match="flight deadline"), sdk, sdk.flight():
        sdk.rc_feedback(sample, flight_deadline=100.010)
    assert RC(1).channels not in backend.events
    assert "land" in backend.events


def test_rejected_command_not_logged_as_actual_call():
    sdk, backend = driver()
    rows, old = [], []
    with pytest.raises(ValueError), sdk, sdk.flight():
        sdk.rc_feedback(lambda: RC(21), on_dispatch=lambda *args: old.append(args),
                        on_dispatch_timed=lambda *args: rows.append(args))
    assert rows == [] and old == [(RC(21), "failed")]
    assert backend.events[-4:] == [RC().channels, RC().channels, "land", "end"]


def test_failed_send_timestamps_and_primary_error_preserved():
    sdk, backend = driver(fail=True)
    rows = []
    def recorder(*args):
        rows.append(args)
        raise ValueError("recorder failure")
    with pytest.raises(OSError, match="send failure") as error, sdk, sdk.flight():
        sdk.rc_feedback(lambda: RC(2), on_dispatch_timed=recorder)
    assert rows == [(RC(2), "failed", 0., .002)]
    assert any("recorder failure" in note for note in error.value.__notes__)
    assert backend.events[-4:] == [RC().channels, RC().channels, "land", "end"]


def test_timed_callback_failure_still_triggers_cleanup():
    sdk, backend = driver()
    def recorder(*args):
        raise RuntimeError("recorder failure")
    with pytest.raises(RuntimeError, match="recorder failure"), sdk, sdk.flight():
        sdk.rc_feedback(lambda: RC(2), on_dispatch_timed=recorder)
    assert backend.events[-4:] == [RC().channels, RC().channels, "land", "end"]


def test_recorded_synthetic_trial_is_accepted_by_identifier(tmp_path, monkeypatch):
    from collections import deque
    from time import sleep
    import numpy as np
    from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
    from drone_capture.storage import calibration
    from scripts.diagnostics.identify_dynamics import identify

    sdk, backend = driver()
    monkeypatch.setattr(calibration, "monotonic", backend.clock.monotonic)
    t = np.arange(421) / 120
    def step(v):
        v = np.maximum(v, 0)
        return v - .3 * (1 - np.exp(-v / .3))
    displacement = 8 * (step(t - 1.2) - step(t - 2.0))
    positions = displacement[:, None] * np.array([-.002, .0003, .005])
    frames = deque(OptiTrackSnapshot(OptiTrackSampleState.VALID,
        OptiTrackMeasurement(15, i, *p, 0., 0., 0., 1., True, True, time, time, 0), 0., i)
        for i, (time, p) in enumerate(zip(t, positions)))

    class Tracker:
        def wait_for_new_measurement(self, timeout):
            if frames:
                return frames.popleft()
            sleep(timeout)
            raise TimeoutError

    commands = iter([RC()] * 20 + [RC(8)] * 16 + [RC()] * 35 + [None])
    output = tmp_path / "trial"
    with calibration.record_calibration(Tracker(), output) as recorder, sdk, sdk.flight():
        sdk.rc_feedback(lambda: next(commands), on_dispatch_timed=recorder.on_dispatch)
    result = identify(output / "measurements.csv", output / "commands.csv", source_clock=True)
    assert result["gain"] == pytest.approx([-.002, .0003, .005], abs=1e-8)
    assert result["delay_s"] == pytest.approx(.2)
    assert result["tau_s"] == pytest.approx(.3)


@pytest.mark.parametrize(("stall", "bound", "late"), [(.03, None, True), (.03, .2, False), (.21, .2, True)])
def test_long_flight_lateness_bound(stall, bound, late):
    sdk, backend = driver()
    samples = []

    def sample():
        samples.append(backend.clock.now)
        if len(samples) == 3:
            backend.clock.sleep(stall)  # e.g. a GIL or scheduler hiccup inside one tick
        return RC(1) if len(samples) < 8 else None

    options = {} if bound is None else {"max_lateness_s": bound}
    with sdk, sdk.flight():
        if late:
            with pytest.raises(TimeoutError, match="Zamujen termin RC"):
                sdk.rc_feedback(sample, flight_deadline=10., **options)
        else:
            sdk.rc_feedback(sample, flight_deadline=10., **options)
            assert len(samples) == 8
    assert "land" in backend.events


@pytest.mark.parametrize("options", [{"max_lateness_s": .3, "flight_deadline": 10.}, {"max_lateness_s": .2}])
def test_lateness_bound_is_limited_to_deadline_flights(options):
    sdk, backend = driver()
    with sdk, sdk.flight():
        with pytest.raises(ValueError, match="lateness"):
            sdk.rc_feedback(lambda: None, **options)

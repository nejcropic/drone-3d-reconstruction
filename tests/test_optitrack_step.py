from contextlib import contextmanager
from types import SimpleNamespace

import pytest

from examples.drone import optitrack_step
from drone_capture.hardware._sdk import _SdkDriver
from drone_capture.models import RC
from examples.drone.simulate_trajectory_segment import advance, pose


@pytest.mark.parametrize("failure", [None, "stale", "dispatch", "drift", "stale_settle"])
def test_step_exits_flight_on_arrival_or_failure(monkeypatch, failure):
    events = []
    records = []
    dispatches = []
    now = 0.0
    motion_commands = 0

    def latest_status():
        if (failure == "stale_settle" and events) or (failure == "stale" and motion_commands):
            return pose(0, (0, 0, 0), 0)
        position = (0.1, 0, 0) if motion_commands == 1 else (0, 0, 0)
        if failure == "drift":
            position = (now * 0.08, 0, 0)
        return pose(round(now * 20), position, 0)

    @contextmanager
    def flight(*, before_takeoff):
        sleep(.1)
        before_takeoff()
        events.append("takeoff")
        try:
            yield
        finally:
            events.append("land")

    def send(commands):
        nonlocal now, motion_commands
        events.append(("rc", commands))
        motion_commands += 1
        if failure == "dispatch":
            raise OSError("Simulated RC failure")
        sleep(0.1)

    monkeypatch.setattr(optitrack_step, "monotonic", lambda: now)

    def sleep(seconds):
        nonlocal now
        now = round(now + seconds, 6)

    monkeypatch.setattr(optitrack_step, "sleep", sleep, raising=False)
    def feedback(sample, *, on_dispatch):
        while (command := sample()) is not None:
            try:
                send((command,))
            except OSError:
                on_dispatch(command, "failed")
                raise
            on_dispatch(command, "completed")

    drone = SimpleNamespace(flight=flight, rc_feedback=feedback)
    class Tracker:
        latest_status = property(lambda self: latest_status())

    tracker = Tracker()

    def record(phase, snapshot, now, target, *, command=None, dispatch=""):
        if command is None:
            records.append((phase, target))
        else:
            dispatches.append((phase, command, dispatch))

    if failure in ("drift", "stale_settle"):
        with pytest.raises(TimeoutError):
            optitrack_step.fly_step(drone, tracker, record)
        assert events == ["takeoff", "land"]
        assert records[-1][0] == "settling"
        assert not dispatches
        return
    if failure == "stale":
        with pytest.raises(TimeoutError):
            optitrack_step.fly_step(drone, tracker, record)
    elif failure == "dispatch":
        with pytest.raises(OSError, match="Simulated RC failure"):
            optitrack_step.fly_step(drone, tracker, record)
    else:
        optitrack_step.fly_step(drone, tracker, record,
                               horizontal_response=((0.002, 0), (0, -0.002)))
    assert [event[0] if isinstance(event, tuple) else event for event in events] == [
        "takeoff", "rc", *([] if failure else ["rc"]), "land",
    ]
    assert any(events[1][1][0].channels)
    assert [item[1] for item in dispatches] == [item[1][0] for item in events if isinstance(item, tuple)]
    expected_dispatch = "failed" if failure == "dispatch" else "completed"
    assert all(item[2] == expected_dispatch for item in dispatches)
    if failure:
        assert records[-1] == ("outbound", (0.1, 0, 0))
    else:
        assert events[1][1] == (RC(lr=10),)
        assert records[-2:] == [("return", (0, 0, 0)), ("returned", (0, 0, 0))]


def test_real_step_scheduler_with_historical_velocity_model(monkeypatch, clock):
    position = (0, 1, 0)
    command = RC()
    events = []
    phases = {}

    def sleep(seconds):
        nonlocal position
        if seconds > 0.001:
            position = advance(position, 0, command)
        clock.seconds = round(clock.monotonic() + seconds, 9)

    def send(*channels):
        nonlocal command
        command = RC(*channels)
        events.append(command)

    class Tracker:
        @property
        def latest_status(self):
            return pose(round(clock.monotonic() * 20), position, 0)

    def record(phase, snapshot, now, target, **kwargs):
        phases[phase] = position

    monkeypatch.setattr(optitrack_step, "monotonic", clock.monotonic)
    monkeypatch.setattr(optitrack_step, "sleep", sleep)
    backend = SimpleNamespace(connect=lambda **kwargs: None, end=lambda: None,
                              query_battery=lambda: 90, get_current_state=dict,
                              takeoff=lambda: events.append("takeoff"), land=lambda: events.append("land"),
                              send_rc_control=send)
    with _SdkDriver(backend_factory=lambda host: backend, clock=clock.monotonic, sleep=sleep) as driver:
        reached = optitrack_step.fly_step(driver, Tracker(), record)
    assert not reached
    assert 0.05 < phases["outbound_timeout"][0] < 0.07
    assert phases["returned"][0] <= 0.02
    assert events[0] == "takeoff" and events[-2:] == [RC(), "land"]
    assert all(max(map(abs, rc.channels)) <= 10 for rc in events[1:-1])
    assert clock.monotonic() <= 8

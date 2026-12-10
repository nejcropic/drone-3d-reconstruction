from contextlib import contextmanager
from types import SimpleNamespace

import pytest

from examples.drone import optitrack_step
from examples.drone.simulate_trajectory_segment import pose


@pytest.mark.parametrize("failure", [None, "stale", "dispatch", "drift", "stale_settle"])
def test_step_exits_flight_on_arrival_or_failure(monkeypatch, failure):
    events = []
    records = []
    dispatches = []
    now = 0.0
    motion_commands = 0

    def latest_status():
        if failure == "stale_settle" or (failure == "stale" and motion_commands):
            return pose(0, (0, 0, 0), 0)
        position = (0.1, 0, 0) if motion_commands == 1 else (0, 0, 0)
        if failure == "drift":
            position = (now * 0.08, 0, 0)
        return pose(round(now * 20), position, 0)

    @contextmanager
    def flight():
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
        now += 0.1

    monkeypatch.setattr(optitrack_step, "monotonic", lambda: now)

    def sleep(seconds):
        nonlocal now
        now = round(now + seconds, 6)

    monkeypatch.setattr(optitrack_step, "sleep", sleep, raising=False)
    drone = SimpleNamespace(flight=flight, rc_sequence=send)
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
        optitrack_step.fly_step(drone, tracker, record)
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
        assert records[-2:] == [("return", (0, 0, 0)), ("returned", (0, 0, 0))]

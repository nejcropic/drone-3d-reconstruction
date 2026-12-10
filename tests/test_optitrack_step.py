from contextlib import contextmanager
from types import SimpleNamespace

import pytest

from examples.drone import optitrack_step
from examples.drone.simulate_trajectory_segment import pose


@pytest.mark.parametrize("stale", [False, True])
def test_step_exits_flight_on_arrival_or_stale_pose(monkeypatch, stale):
    events = []
    records = []
    now = 0.0
    polls = 0

    def latest_status():
        nonlocal polls
        polls += 1
        if polls <= 2:
            return pose(0, (0, 0, 0), 0)
        if stale:
            return pose(0, (0, 0, 0), 0)
        if polls == 3:
            return pose(2, (0.1, 0, 0), 0)
        return pose(4, (0, 0, 0), 0)

    @contextmanager
    def flight():
        events.append("takeoff")
        try:
            yield
        finally:
            events.append("land")

    def send(commands):
        nonlocal now
        events.append(("rc", commands))
        now += 0.1

    monkeypatch.setattr(optitrack_step, "monotonic", lambda: now)
    drone = SimpleNamespace(flight=flight, rc_sequence=send)
    class Tracker:
        latest_status = property(lambda self: latest_status())

    tracker = Tracker()

    def record(phase, snapshot, now, target):
        records.append((phase, target))

    if stale:
        with pytest.raises(TimeoutError):
            optitrack_step.fly_step(drone, tracker, record)
    else:
        optitrack_step.fly_step(drone, tracker, record)
    assert [event[0] if isinstance(event, tuple) else event for event in events] == [
        "takeoff", "rc", *([] if stale else ["rc"]), "land",
    ]
    assert any(events[1][1][0].channels)
    if stale:
        assert records[-1] == ("outbound", (0.1, 0, 0))
    else:
        assert records[-2:] == [("return", (0, 0, 0)), ("returned", (0, 0, 0))]

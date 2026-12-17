"""Use the pinned DJITelloPy methods with an in-memory UDP peer only."""

from concurrent.futures import ThreadPoolExecutor
from types import SimpleNamespace
from unittest.mock import Mock

import pytest
from djitellopy import tello

from drone_capture.hardware import _sdk
from drone_capture.hardware.tello import TelloDriver
from drone_capture.models import RC


@pytest.fixture
def peer(monkeypatch):
    host = "192.0.2.1"
    events = []
    responses = {"command": b"ok", "battery?": b"80", "takeoff": b"ok", "land": b"ok"}
    clock = SimpleNamespace(now=100.)

    def sleep(interval):
        assert interval >= 0
        clock.now += interval
        if host in tello.drones:
            tello.drones[host]["state"] = {"bat": 80}

    def send(data, address):
        assert address[0] == host
        command = data.decode()
        events.append(command)
        if responses.get(command) is not None:
            tello.drones[host]["responses"].append(responses[command])

    clock.monotonic = clock.time = lambda: clock.now
    clock.sleep = sleep
    monkeypatch.setattr(tello, "threads_initialized", True)
    monkeypatch.setattr(tello, "drones", {})
    monkeypatch.setattr(tello, "client_socket", SimpleNamespace(sendto=send), raising=False)
    monkeypatch.setattr(tello, "time", clock)
    monkeypatch.setattr(_sdk, "time", clock)
    drone = TelloDriver(host=host, wait_for_state=False)
    drone._sdk._clock, drone._sdk._sleep = clock.monotonic, sleep
    return drone, events, responses, clock


def test_real_sdk_reconnect_discards_queued_packets(peer):
    drone, events, responses, clock = peer
    with drone:
        drone.status()
        queue = tello.drones[drone._sdk.host]["responses"]
        queue.extend([b"error", b"42"])
        assert drone.reconnect(max_attempts=1)["battery_percent"] == 80
        assert events == ["command", "battery?", "command", "battery?"]
        queue.extend([b"ok", b"80"])
        responses.clear()
        start = clock.now
        with pytest.raises(TimeoutError):
            drone.reconnect(timeout_seconds=.35)
        assert 0 < clock.now - start <= .351


def test_real_sdk_landing_rejects_substring_and_end_cannot_land(peer):
    drone, events, responses, _ = peer
    responses["land"] = b"not ok"
    with drone:
        with pytest.raises(RuntimeError, match="NI potrjen"):
            with drone.flight():
                tello.drones[drone._sdk.host]["responses"].append(b"ok")
        assert drone.sdk_landing_pending
        assert events.count("land") == 2
        drone.confirm_sdk_landed()
    assert events.count("land") == 2
    assert not tello.drones


def test_emergency_inside_feedback_forbids_cleanup_rc():
    backend = Mock()
    backend.query_battery.return_value = 80
    backend.get_current_state.return_value = {}
    drone = TelloDriver()
    drone._sdk._factory = lambda host: backend
    with drone:
        with pytest.raises(RuntimeError):
            with drone.flight():
                drone.rc_feedback(lambda: drone.emergency_stop() or RC(lr=1))
        backend.send_rc_control.assert_not_called()
        backend.land.assert_not_called()
        drone.confirm_sdk_landed()


def test_unanswered_takeoff_requires_operator_even_after_generic_ok(peer):
    drone, events, responses, _ = peer
    responses["takeoff"] = None
    with drone:
        with pytest.raises(TimeoutError) as error:
            with drone.flight():
                pytest.fail("No flight authorization")
        assert error.value.preserve_drone_wifi and drone.sdk_landing_pending
        assert events.count("takeoff") == events.count("land") == 1
        drone.confirm_sdk_landed()
    assert events.count("land") == 1


def test_takeoff_poll_owns_reply_and_keeps_telemetry_fresh(peer):
    drone, events, responses, clock = peer
    responses["takeoff"] = None
    polls = []

    def poll():
        polls.append(drone.telemetry_status())
        assert events[-1] == "takeoff"
        if len(polls) == 1:
            for command in (drone.status, drone.land, lambda: drone.pulse(RC(lr=1), 0.1)):
                with pytest.raises(RuntimeError, match="during takeoff"):
                    command()
        if len(polls) == 60:
            tello.drones[drone._sdk.host]["responses"].append(b"ok")

    with drone:
        with drone.flight(during_takeoff=poll, require_landing_confirmation=True):
            assert len(polls) == 60 and polls[-1].fresh
            assert drone.telemetry_status().fresh
            assert clock.now < 101
        assert drone.sdk_landing_pending
        assert events.count("takeoff") == events.count("land") == 1
        drone.confirm_sdk_landed()


@pytest.mark.parametrize("emergency", [True, False])
def test_abort_pending_takeoff_has_no_rc_or_second_takeoff(peer, emergency):
    drone, events, responses, _ = peer
    responses["takeoff"] = None

    def poll():
        if emergency:
            drone.emergency_stop()
        raise RuntimeError("operator abort")

    with drone:
        with pytest.raises(RuntimeError, match="operator abort"):
            with drone.flight(during_takeoff=poll, require_landing_confirmation=True):
                pytest.fail("No control before ACK")
        assert events == ["command", "battery?", "takeoff", "emergency" if emergency else "land"]
        assert drone.sdk_landing_pending
        drone.confirm_sdk_landed()


def test_recheck_after_battery_and_pacing_can_block_takeoff(peer):
    drone, events, _, clock = peer
    def stale():
        assert events[-1] == "battery?"
        assert clock.now >= 100.19
        raise TimeoutError("stale pose")
    with drone, pytest.raises(TimeoutError, match="stale pose"), drone.flight(before_takeoff=stale):
        pytest.fail("Must fail preflight")
    assert events == ["command", "battery?"]


def test_another_owner_cannot_overwrite_or_detach_session(peer):
    drone, events, _, _ = peer
    with drone, ThreadPoolExecutor(max_workers=1) as pool:
        drone.status()
        for operation in (drone.reconnect, drone.close, drone.status):
            with pytest.raises(RuntimeError, match="owner thread"):
                pool.submit(operation).result()
        with TelloDriver(host=drone._sdk.host) as other, pytest.raises(RuntimeError, match="already open"):
            other.status()
        assert drone.status()["battery_percent"] == 80
    assert events == ["command", "battery?", "battery?"]


def test_streamoff_timeout_does_not_leak_host_registration(peer):
    drone, events, _, _ = peer
    with pytest.raises(TimeoutError, match="streamoff"), drone:
        drone.status()
        drone._sdk._backend.stream_on = True
    assert not tello.drones
    assert events[-1] == "streamoff"


def test_malformed_battery_response_cannot_authorize_takeoff(peer):
    drone, events, responses, _ = peer
    responses["battery?"] = b"9_0"
    with pytest.raises(RuntimeError, match="battery"), drone, drone.flight():
        pytest.fail("Malformed battery reading")
    assert "takeoff" not in events

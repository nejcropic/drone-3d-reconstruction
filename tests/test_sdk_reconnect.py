from unittest.mock import Mock

import pytest

from drone_capture.hardware._sdk import _SdkDriver
from drone_capture.hardware._sdk_link import TelemetryMonitor
from drone_capture.hardware.tello import TelloDriver
from drone_capture.ui import sdk_recovery


class Clock:
    def __init__(self):
        self.now = 0.

    def monotonic(self):
        return self.now

    def sleep(self, seconds):
        self.now = round(self.now + seconds, 9)


class Backend:
    def __init__(self, clock, *, fresh=True):
        self.clock = clock
        self.events = []
        self.state = {"bat": 80}
        self.state_tick = 0
        self.fresh = fresh
        self.responses = {"command": "ok", "battery?": "80"}
        self.command_duration = 0.1
        self.land_fails = False

    def connect(self, **kwargs):
        self.events.append("connect")

    def get_current_state(self):
        tick = int(self.clock.now * 10 + 1e-8)
        if self.fresh and tick > self.state_tick:
            self.state = {"bat": 80}
            self.state_tick = tick
        return self.state

    def send_command_with_return(self, command, timeout):
        self.events.append((command, timeout, self.clock.now))
        self.clock.sleep(self.command_duration)
        return self.responses[command]

    def query_battery(self):
        return 80

    def takeoff(self):
        self.events.append("takeoff")

    def send_rc_control(self, *channels):
        self.events.append(channels)

    def land(self):
        self.events.append("land")
        if self.land_fails:
            raise TimeoutError("land ACK lost")

    def emergency(self):
        self.events.append("emergency")

    def end(self):
        self.events.append("end")


def driver(*, fresh=True):
    clock = Clock()
    backend = Backend(clock, fresh=fresh)
    sdk = _SdkDriver(backend_factory=lambda host: backend, clock=clock.monotonic, sleep=clock.sleep)
    drone = TelloDriver()
    drone._sdk = sdk
    return drone, backend, clock


def test_first_cached_telemetry_not_fresh_and_identical_values_are_new_packet():
    m = TelemetryMonitor()
    state = {"bat": 80}
    assert not m.observe(state, 1).fresh
    assert not m.observe(state, 1.05).fresh
    same_values = dict(state)
    result = m.observe(same_values, 1.1)
    assert result.fresh
    assert result.age_upper_bound_seconds == pytest.approx(.05)
    assert not m.observe(same_values, 1.41).fresh


def test_long_poll_gap_does_not_make_old_packet_fresh():
    m = TelemetryMonitor()
    m.observe({"bat": 80}, 1)
    s = {"bat": 80}
    assert not m.observe(s, 4).fresh
    assert m.observe(dict(s), 4.05).fresh


def test_poll_delayed_after_cache_read_is_not_reported_fresh():
    m = TelemetryMonitor()
    m.observe({"bat": 80}, 1)
    delayed = m.observe({"bat": 80}, 1.05, completed_at=1.5)
    assert not delayed.fresh and delayed.age_upper_bound_seconds == .5


def test_invalid_packets_and_backwards_clock():
    m = TelemetryMonitor()
    m.observe({"bat": 80}, 1)
    invalid = m.observe({"bat": True}, 1.05)
    assert not invalid.fresh and invalid.state is None
    assert not m.observe({}, 1.1).fresh
    packet = {"bat": 80, "pitch": 1}
    assert m.observe(packet, 1.15).state is packet  # the packet itself, for diagnostics
    with pytest.raises(ValueError):
        m.observe({}, 1.)


def test_passive_poll_uses_no_command_and_never_opens_connection():
    drone, backend, clock = driver()
    with drone:
        with pytest.raises(RuntimeError):
            drone.telemetry_status()
        assert not backend.events
        drone.status()
        assert not drone.telemetry_status().fresh
        clock.sleep(.1)
        assert drone.telemetry_status().fresh
        assert backend.events == ["connect"]


def test_reconnect_on_same_backend_requires_fresh_telemetry():
    drone, backend, _ = driver()
    with drone:
        drone.status()
        report = drone.reconnect()
        assert report['connected'] and report['attempts'] == 1
        assert report['battery_percent'] == 80 and not report['landing_pending']
        assert [e[0] for e in backend.events if isinstance(e, tuple)] == ['command', 'battery?']
        assert backend.events.count('connect') == 1
        assert 'takeoff' not in backend.events and 'emergency' not in backend.events
        assert 'end' not in backend.events


def test_stale_telemetry_rejected_with_three_attempt_limit():
    drone, backend, clock = driver(fresh=False)
    with drone:
        drone.status()
        with pytest.raises(TimeoutError, match='after 3 attempts'):
            drone.reconnect()
        assert sum(isinstance(e, tuple) and e[0] == 'command' for e in backend.events) == 3
        assert clock.now <= 5
        assert 'takeoff' not in backend.events


def test_bad_ack_or_battery_not_accepted():
    drone, backend, _ = driver()
    with drone:
        drone.status()
        backend.responses['command'] = 'not ok'
        with pytest.raises(TimeoutError, match='not acknowledged'):
            drone.reconnect(max_attempts=1)
        backend.responses['command'] = 'ok'
        backend.responses['battery?'] = 'ok'
        with pytest.raises(TimeoutError, match='battery response'):
            drone.reconnect(max_attempts=1)


def test_late_response_does_not_authorize_recovery():
    drone, backend, _ = driver()
    backend.command_duration = 1.
    with drone:
        drone.status()
        with pytest.raises(TimeoutError, match='deadline'):
            drone.reconnect(timeout_seconds=.4)
        assert len([e for e in backend.events if isinstance(e, tuple)]) == 1


def test_late_probe_rejected_even_with_time_left_in_overall_budget():
    drone, backend, _ = driver()
    backend.command_duration = .51
    with drone:
        drone.status()
        with pytest.raises(TimeoutError, match="deadline"):
            drone.reconnect(max_attempts=1)
        assert [e[0] for e in backend.events if isinstance(e, tuple)] == ["command"]


def test_reconnect_guard_during_flight_and_retained_landing():
    drone, backend, _ = driver()
    backend.land_fails = True
    with drone:
        with pytest.raises(RuntimeError, match='NI potrjen'):
            with drone.flight():
                with pytest.raises(RuntimeError, match='active operation'):
                    drone.reconnect()
        assert drone.sdk_landing_pending
        assert drone.reconnect()['landing_pending']
        assert drone.sdk_landing_pending
        assert 'end' not in backend.events
        with pytest.raises(RuntimeError):
            with drone.flight():
                pass
        drone.confirm_sdk_landed()
    assert backend.events.count('takeoff') == 1
    assert 'emergency' not in backend.events


@pytest.mark.parametrize('kwargs', [{'max_attempts':4}, {'max_attempts':True}, {'timeout_seconds':6}, {'timeout_seconds':float('nan')}])
def test_invalid_bounds(kwargs):
    drone, backend, _ = driver()
    with drone:
        drone.status()
        with pytest.raises(ValueError):
            drone.reconnect(**kwargs)
        assert backend.events == ['connect']


def test_operator_reconnect_keeps_physical_confirmation_required(monkeypatch):
    drone = Mock()
    drone.sdk_landing_pending = True
    drone.confirm_sdk_landed.side_effect = lambda: setattr(drone, 'sdk_landing_pending', False)
    answers = iter(['RECONNECT', 'PRISTAL'])
    monkeypatch.setattr('builtins.input', lambda _: next(answers))
    sdk_recovery.handle_sdk_landing(drone)
    drone.reconnect.assert_called_once_with()
    drone.confirm_sdk_landed.assert_called_once_with()
    drone.emergency_stop.assert_not_called()
    drone.land.assert_not_called()

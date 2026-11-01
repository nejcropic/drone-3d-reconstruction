from types import SimpleNamespace
import threading
import time
from unittest.mock import patch

import pytest

from drone_capture.hardware._native_hover import _NativeHover, _decode_native_flight_ints
from drone_capture.hardware._photo import create_photo_backend
from drone_capture.hardware.tello import PhotoCaptureTimeout


def state(*, battery=80, height=0, em_ground=1, em_sky=0, fly_mode=6,
          electrical_machinery_state=0):
    return SimpleNamespace(battery_percentage=battery, battery_low=0, battery_lower=0,
                           height=height, em_ground=em_ground, em_sky=em_sky,
                           fly_mode=fly_mode, electrical_machinery_state=electrical_machinery_state,
                           recv_time="sample")


class SimulatedNativeBackend:
    EVENT_FLIGHT_DATA = object()

    def __init__(self, *, initial=state(), takeoff_mode="confirm", confirm_landing=True):
        self.callback = None
        self.initial = initial
        self.takeoff_mode = takeoff_mode
        self.confirm_landing = confirm_landing
        self.events = []
        self.land_lock = threading.Lock()
        self.concurrent_lands = 0
        self.raw_payload = None

    def get_last_flight_payload(self):
        return self.raw_payload

    def subscribe(self, event, callback):
        assert event is self.EVENT_FLIGHT_DATA
        self.callback = callback
        if self.initial is not None:
            self.emit(self.initial)

    def unsubscribe(self, event, callback):
        assert event is self.EVENT_FLIGHT_DATA
        assert callback is self.callback
        self.callback = None

    def emit(self, flight_data):
        if self.callback:
            self.callback(sender=self, data=flight_data)

    def takeoff(self):
        self.events.append("takeoff")
        if self.takeoff_mode == "confirm":
            self.emit(state(height=35, em_ground=0, em_sky=1))
            return True
        if self.takeoff_mode == "fail":
            return False
        return True

    def land(self):
        assert self.callback is not None, "Receiver must remain subscribed through landing confirmation."
        if not self.land_lock.acquire(blocking=False):
            self.concurrent_lands += 1
            self.land_lock.acquire()
        try:
            self.events.append("land")
            if self.confirm_landing:
                def report_ground():
                    for _ in range(3):
                        time.sleep(0.012)
                        self.emit(state(height=0, em_ground=1))
                threading.Thread(target=report_ground, daemon=True).start()
            return True
        finally:
            self.land_lock.release()


def guard_for(backend, **kwargs):
    guard = _NativeHover(backend, min_battery=50,
                         ground_confirmed=kwargs.pop("ground_confirmed", False),
                         max_seconds=kwargs.pop("max_seconds", 1.0),
                         telemetry_timeout=kwargs.pop("telemetry_timeout", 0.5))
    guard.PREFLIGHT_TIMEOUT = kwargs.pop("preflight_timeout", 0.03)
    guard.TAKEOFF_TIMEOUT = kwargs.pop("takeoff_timeout", 0.03)
    guard.SETTLE_SECONDS = kwargs.pop("settle_seconds", 0.005)
    guard.LAND_TIMEOUT = kwargs.pop("land_timeout", 0.2)
    guard.POLL_SECONDS = kwargs.pop("poll_seconds", 0.005)
    return guard


def permit_simulated_flight_only(guard):
    # Exercise watchdog/cleanup paths with fakes while production semantics stay fail-closed.
    guard._validate_preflight = lambda: None


def assert_cleaned(guard, backend):
    assert backend.callback is None
    if guard._thread is not None:
        assert not guard._thread.is_alive()


def assert_waiting_for_operator(guard, backend):
    assert guard.landing_unconfirmed is True
    assert backend.callback is guard._telemetry_callback
    if guard._thread is not None:
        assert not guard._thread.is_alive()
    guard.confirm_operator_landed()
    assert_cleaned(guard, backend)


def feed_initial_telemetry(guard, backend):
    guard._telemetry(sender=backend, data=backend.initial)


def test_low_battery_blocks_takeoff_and_cleans_subscription():
    backend = SimulatedNativeBackend(initial=state(battery=49))
    with pytest.raises(RuntimeError, match="baterija"):
        with guard_for(backend).flight():
            pytest.fail("Low battery must block before yielding.")
    assert backend.events == []
    assert backend.callback is None


def test_missing_telemetry_blocks_takeoff_without_landing_attempt():
    backend = SimulatedNativeBackend(initial=None)
    guard = guard_for(backend)
    with pytest.raises(RuntimeError, match="native telemetrija ni sveza") as caught:
        with guard.flight():
            pytest.fail("Missing telemetry must block before yielding.")
    assert caught.value.diagnostics["failure_kind"] == "native_preflight_rejected"
    assert caught.value.diagnostics["sample_received"] is False
    assert caught.value.diagnostics["fields"] is None
    assert backend.events == []
    assert backend.callback is None
    assert_cleaned(guard, backend)


def test_operator_ground_confirmation_allows_em_ground_zero_with_fresh_safe_telemetry():
    backend = SimulatedNativeBackend(initial=state(
        battery=85, height=0, em_ground=0, em_sky=0, fly_mode=6,
        electrical_machinery_state=0,
    ))
    guard = guard_for(backend, ground_confirmed=True)
    feed_initial_telemetry(guard, backend)
    guard._validate_preflight()
    report = guard._preflight_report()
    assert report["ground_confirmed_by_operator"] is True
    assert report["ground_state_semantics_confirmed_by_sensor"] is False
    assert report["fields"]["em_ground"] == 0
    assert report["fields"]["height"] == 0
    assert backend.events == []


def test_operator_confirmed_ground_reaches_one_takeoff_and_fresh_airborne_signal():
    backend = SimulatedNativeBackend(initial=state(
        battery=85, height=0, em_ground=0, em_sky=0,
    ))
    guard = guard_for(backend, ground_confirmed=True)
    with pytest.raises(RuntimeError, match="PRISTANEK NI POTRJEN"):
        with guard.flight():
            assert backend.events.count("takeoff") == 1
    assert backend.events.count("takeoff") == 1
    assert backend.events.count("land") == 1
    assert guard._landing_confirmed is False
    assert_waiting_for_operator(guard, backend)


def test_user_confirmation_is_required_even_with_ground_like_telemetry():
    backend = SimulatedNativeBackend(initial=state(height=0, em_ground=0, em_sky=0))
    guard = guard_for(backend)
    feed_initial_telemetry(guard, backend)
    with pytest.raises(RuntimeError, match="operater ni potrdil") as caught:
        guard._validate_preflight()
    assert caught.value.diagnostics["fields"]["em_ground"] == 0
    assert backend.events == []


@pytest.mark.parametrize("height,em_sky", [(0, 1), (10, 0)])
def test_obviously_airborne_or_invalid_telemetry_blocks_confirmed_takeoff(height, em_sky):
    backend = SimulatedNativeBackend(initial=state(height=height, em_ground=0, em_sky=em_sky))
    guard = guard_for(backend, ground_confirmed=True)
    feed_initial_telemetry(guard, backend)
    with pytest.raises(RuntimeError, match="Vzlet zavrnjen"):
        guard._validate_preflight()
    assert backend.events == []


def test_ground_confirmation_does_not_require_exact_zero_height():
    backend = SimulatedNativeBackend(initial=state(height=-1, em_ground=0, em_sky=0))
    guard = guard_for(backend, ground_confirmed=True)
    feed_initial_telemetry(guard, backend)
    guard._validate_preflight()
    assert backend.events == []


def test_native_signed_and_unsigned_int16_fields_are_decoded_correctly():
    payload = bytearray(24)
    payload[0:2] = b"\xf6\xff"  # signed height -10
    payload[15:17] = b"\x28\x10"  # unsigned 4136, TelloPy helper reports -61400
    decoded = _decode_native_flight_ints(payload)
    assert decoded["height"] == -10
    assert decoded["drone_fly_time_left"] == 4136


def test_preflight_uses_corrected_values_from_matching_raw_packet():
    backend = SimulatedNativeBackend(initial=state(height=0, em_ground=0, em_sky=0))
    payload = bytearray(24)
    payload[0:2] = b"\x00\x00"
    payload[15:17] = b"\x28\x10"
    backend.raw_payload = ("sample", bytes(payload))
    report = guard_for(backend).snapshot_preflight(timeout=0.03)
    assert report["fields"]["height"] == 0
    assert report["fields"]["drone_fly_time_left"] == 4136
    assert report["fields"]["integer_decode_source"] == "project_adapter_raw_packet"


def test_photo_backend_observes_flight_packet_without_local_constant_error():
    class FakeTello:
        LOG_WARN = 1

        def __init__(self, port=None):
            pass

        def set_loglevel(self, level):
            pass

        def _Tello__process_packet(self, data, recv_time):
            return True

    with patch("tellopy.Tello", FakeTello):
        backend = create_photo_backend(local_port=0)
    packet = bytearray(35)
    packet[0] = 0xCC
    packet[5:7] = (0x56).to_bytes(2, "little")
    packet[9:33] = bytes(range(24))
    backend._Tello__process_packet(packet, "sample")
    assert backend.get_last_flight_payload() == ("sample", bytes(range(24)))


def test_preflight_snapshot_records_raw_fields_without_flight_commands():
    backend = SimulatedNativeBackend(initial=state(height=-3, em_ground=0))
    guard = guard_for(backend)
    report = guard.snapshot_preflight(timeout=0.03)
    assert report["sample_received"] is True
    assert report["sample_age_seconds"] >= 0
    assert report["fields"]["height"] == -3
    assert report["fields"]["em_ground"] == 0
    assert "signed little-endian int16" in report["field_interpretation"]["height"]
    assert report["takeoff_allowed"] is False
    assert backend.events == []
    assert backend.callback is None


@pytest.mark.parametrize("takeoff_mode", ["fail", "no_confirmation"])
def test_failed_or_unconfirmed_takeoff_is_landed_once(takeoff_mode):
    backend = SimulatedNativeBackend(takeoff_mode=takeoff_mode)
    guard = guard_for(backend, takeoff_timeout=0.025)
    permit_simulated_flight_only(guard)
    with pytest.raises(RuntimeError, match="poslan|potrjen") as caught:
        with guard.flight():
            pass
    assert backend.events.count("takeoff") == 1
    assert backend.events.count("land") == 1
    assert guard._landing_confirmed is False, (guard._landing_error, guard._snapshot(), guard._fault,
                                              guard._post_land_telemetry_samples, guard._land_command_time,
                                              backend.concurrent_lands)
    assert_waiting_for_operator(guard, backend)
    assert backend.callback is None


def test_photo_timeout_propagates_and_lands():
    backend = SimulatedNativeBackend()
    guard = guard_for(backend)
    permit_simulated_flight_only(guard)
    with pytest.raises(PhotoCaptureTimeout) as caught:
        with guard.flight():
            error = PhotoCaptureTimeout("simulated photo timeout", {"request_id": "test"})
            raise error
    assert backend.events.count("land") == 1
    assert guard._landing_confirmed is False, (guard._landing_error, guard._snapshot(), guard._fault,
                                              guard._post_land_telemetry_samples, guard._land_command_time,
                                              backend.concurrent_lands)
    assert "pomen native talnih indikatorjev" in caught.value.landing_error
    assert_waiting_for_operator(guard, backend)


def test_ctrl_c_attempts_landing_and_is_not_swallowed():
    backend = SimulatedNativeBackend()
    guard = guard_for(backend)
    permit_simulated_flight_only(guard)
    with pytest.raises(KeyboardInterrupt) as caught:
        with guard.flight():
            raise KeyboardInterrupt()
    assert backend.events.count("land") == 1
    assert guard._landing_confirmed is False
    assert "pomen native talnih indikatorjev" in caught.value.landing_error
    assert_waiting_for_operator(guard, backend)


def test_lost_telemetry_triggers_independent_landing_during_blocked_body():
    backend = SimulatedNativeBackend()
    guard = guard_for(backend, telemetry_timeout=0.04)
    permit_simulated_flight_only(guard)
    with pytest.raises(RuntimeError, match="zastarela") as caught:
        with guard.flight():
            time.sleep(0.12)
    assert backend.events.count("land") == 1
    assert guard._landing_confirmed is False
    assert backend.concurrent_lands == 0
    assert_waiting_for_operator(guard, backend)


def test_maximum_flight_time_triggers_watchdog_landing():
    backend = SimulatedNativeBackend()
    guard = guard_for(backend, max_seconds=0.04)
    permit_simulated_flight_only(guard)
    with pytest.raises(RuntimeError, match="najdaljsa dovoljena doba") as caught:
        with guard.flight():
            time.sleep(0.12)
    assert backend.events.count("land") == 1
    assert guard._landing_confirmed is False
    assert_waiting_for_operator(guard, backend)


def test_ground_like_telemetry_does_not_confirm_landing_and_error_is_reported():
    backend = SimulatedNativeBackend(confirm_landing=True)
    guard = guard_for(backend, land_timeout=0.08)
    permit_simulated_flight_only(guard)
    with pytest.raises(RuntimeError, match="PRISTANEK NI POTRJEN") as caught:
        with guard.flight():
            pass
    assert backend.events.count("land") == 1
    assert guard._landing_confirmed is False
    assert caught.value.diagnostics["landing_status"] == "unverified"
    assert caught.value.diagnostics["telemetry_received_after_land_command"] >= 3
    assert_waiting_for_operator(guard, backend)


def test_landing_failure_does_not_mask_photo_timeout():
    backend = SimulatedNativeBackend(confirm_landing=False)
    guard = guard_for(backend, land_timeout=0.04)
    permit_simulated_flight_only(guard)
    with pytest.raises(PhotoCaptureTimeout) as caught:
        with guard.flight():
            raise PhotoCaptureTimeout("photo timeout", {"request_id": "native-photo-1"})
    assert "Pristanek ni potrjen" in caught.value.landing_error
    assert caught.value.diagnostics["landing_error"] == caught.value.landing_error
    assert_waiting_for_operator(guard, backend)


def test_landing_send_failure_is_separate_and_keeps_receiver_open():
    class SendFailureBackend(SimulatedNativeBackend):
        def land(self):
            assert self.callback is not None
            self.events.append("land")
            raise OSError("simulated UDP send failure")

    backend = SendFailureBackend()
    guard = guard_for(backend, land_timeout=0.025)
    permit_simulated_flight_only(guard)
    with pytest.raises(PhotoCaptureTimeout) as caught:
        with guard.flight():
            raise PhotoCaptureTimeout("original photo failure", {"request_id": "x"})
    assert str(caught.value) == "original photo failure"
    assert "simulated UDP send failure" in caught.value.landing_error
    assert caught.value.diagnostics["landing"]["land_send_result"] is None
    assert backend.events.count("land") == 1
    assert backend.callback is guard._telemetry_callback
    assert_waiting_for_operator(guard, backend)


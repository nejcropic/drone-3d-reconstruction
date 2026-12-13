from contextlib import nullcontext
from io import BytesIO
import unittest
from unittest.mock import MagicMock, patch

import pytest
from PIL import Image

from drone_capture.hardware.tello import RC, TelloDriver
from drone_capture.hardware._sdk import _SdkDriver
from drone_capture.hardware._photo import _PhotoDriver


class UnifiedDriverTests(unittest.TestCase):
    def setUp(self):
        self.sdk, self.photo = MagicMock(), MagicMock()
        self.sdk._may_be_flying = False
        self.sdk.min_battery = 50
        self.sdk.flight.side_effect = lambda: nullcontext(self.sdk)
        self.sdk.camera.side_effect = lambda: nullcontext("reader")
        self.photo.hover_for_photos.side_effect = lambda *args, **kwargs: nullcontext()
        for name, adapter in (("_SdkDriver", self.sdk), ("_PhotoDriver", self.photo)):
            patcher = patch(f"drone_capture.hardware.tello.{name}", return_value=adapter)
            patcher.start()
            self.addCleanup(patcher.stop)
        self.driver = TelloDriver()

    def test_context_without_operations_does_not_connect(self):
        with self.driver:
            pass
        self.sdk.__enter__.assert_not_called()
        self.photo.__enter__.assert_not_called()

    def test_photo_selects_native_without_opening_sdk(self):
        with self.driver as drone:
            result = drone.take_photo(timeout=5)
        self.assertIs(result, self.photo.take_photo.return_value)
        self.photo.take_photo.assert_called_once_with(timeout=5)
        self.sdk.__enter__.assert_not_called()
        self.photo.close.assert_called_once()

    def test_protocol_switch_requires_a_new_session(self):
        with self.driver as drone:
            drone.status()
            with self.assertRaisesRegex(RuntimeError, "isti seji"):
                drone.take_photo()
        self.sdk.close.assert_called_once()
        self.photo.__enter__.assert_not_called()

    def test_photo_during_flight_rejected_and_flight_context_unwinds(self):
        with self.driver as drone:
            with self.assertRaisesRegex(RuntimeError, "Med letom"), drone.flight():
                drone.take_photo()
        self.photo.__enter__.assert_not_called()
        self.sdk.close.assert_called_once()

    def test_photo_hover_uses_native_adapter_under_guarded_context(self):
        with self.driver as drone:
            with drone.photo_hover(ground_confirmed=True, max_seconds=90, telemetry_timeout=3):
                self.assertEqual(drone._active_operation, "photo_hover")
        self.photo.hover_for_photos.assert_called_once_with(
            50, max_seconds=90, telemetry_timeout=3, ground_confirmed=True)
        self.photo.__enter__.assert_called_once()
        self.sdk.__enter__.assert_not_called()

    def test_preflight_snapshot_uses_native_without_quality_or_flight_commands(self):
        self.photo.preflight_snapshot.return_value = {"sample_received": True}
        with self.driver as drone:
            report = drone.photo_preflight_snapshot(timeout=4)
        self.assertEqual(report, {"sample_received": True})
        self.photo.preflight_snapshot.assert_called_once_with(50, timeout=4)
        self.photo.set_photo_quality.assert_not_called()
        self.photo.take_photo.assert_not_called()
        self.photo.hover_for_photos.assert_not_called()
        self.sdk.__enter__.assert_not_called()

    def test_photo_during_preview_rejected(self):
        with self.driver as drone:
            with drone.camera() as reader:
                self.assertEqual(reader, "reader")
                with self.assertRaises(RuntimeError):
                    drone.take_photo()
        self.photo.__enter__.assert_not_called()

    def test_pulse_uses_existing_flight_session(self):
        command = RC(fb=10)
        with self.driver as drone, drone.flight():
            drone.pulse(command, 1)
        self.sdk.pulse.assert_called_once_with(command, 1)
        self.sdk.__enter__.assert_called_once()

    def test_pulse_without_flight_never_opens_a_protocol(self):
        with self.driver as drone, self.assertRaises(RuntimeError):
            drone.pulse(RC(), 1)
        self.sdk.__enter__.assert_not_called()

    def test_operations_require_context(self):
        with self.assertRaises(RuntimeError):
            self.driver.status()

    def test_uncertain_airborne_state_blocks_protocol_switch(self):
        with self.driver as drone:
            drone.status()
            self.sdk._may_be_flying = True
            with self.assertRaises(RuntimeError):
                drone.take_photo()
        self.photo.__enter__.assert_not_called()

    def test_real_adapters_in_separate_sessions_with_fake_transports(self):
        sdk_transport, photo_transport = MagicMock(), MagicMock()
        sdk_transport.query_battery.return_value = 82
        sdk_transport.get_current_state.return_value = {"bat": 82}
        with patch("drone_capture.hardware.tello._SdkDriver",
                   side_effect=lambda **kwargs: _SdkDriver(**kwargs, backend_factory=lambda host: sdk_transport)), \
             patch("drone_capture.hardware.tello._PhotoDriver",
                   side_effect=lambda **kwargs: _PhotoDriver(**kwargs, backend_factory=lambda: photo_transport)):
            driver = TelloDriver()
        image = BytesIO()
        Image.new("RGB", (16, 16)).save(image, format="JPEG")
        photo_transport.take_picture.side_effect = lambda: driver._photo._on_file(
            None, photo_transport, image.getvalue())
        with driver as drone:
            self.assertEqual(drone.status()["battery_percent"], 82)
        with driver as drone:
            photo = drone.take_photo()
            self.assertEqual(photo.jpeg, image.getvalue())
        with driver as drone:
            self.assertEqual(drone.status()["battery_percent"], 82)
        self.assertEqual(sdk_transport.connect.call_count, 2)
        self.assertEqual(sdk_transport.end.call_count, 2)
        photo_transport.quit.assert_called_once()
        sdk_transport.takeoff.assert_not_called()
        photo_transport.takeoff.assert_not_called()


def test_connection_failure_still_pins_protocol(monkeypatch):
    sdk, photo = MagicMock(), MagicMock()
    sdk._may_be_flying = False
    sdk.__enter__.side_effect = [TimeoutError("connection failed"), sdk]
    monkeypatch.setattr("drone_capture.hardware.tello._SdkDriver", lambda **kwargs: sdk)
    monkeypatch.setattr("drone_capture.hardware.tello._PhotoDriver", lambda **kwargs: photo)

    with TelloDriver() as drone:
        with pytest.raises(TimeoutError, match="connection failed"):
            drone.status()
        with pytest.raises(RuntimeError, match="isti seji"):
            drone.take_photo()
        assert drone.status() is sdk.status.return_value
    assert sdk.__enter__.call_count == 2
    photo.__enter__.assert_not_called()


def test_rc_sequence_requires_public_flight_context(monkeypatch):
    sdk = MagicMock()
    sdk._may_be_flying = False
    sdk.flight.return_value = nullcontext()
    monkeypatch.setattr("drone_capture.hardware.tello._SdkDriver", lambda **kwargs: sdk)
    commands = [RC(lr=10), RC(fb=10)]

    with TelloDriver() as drone:
        with pytest.raises(RuntimeError, match="flight"):
            drone.rc_sequence(commands)
        with pytest.raises(RuntimeError, match="flight"):
            drone.rc_feedback(lambda: None)
        sdk.__enter__.assert_not_called()
        with drone.flight():
            drone.rc_sequence(commands)
            drone.rc_feedback(RC)
    sdk.rc_sequence.assert_called_once_with(commands)
    sdk.rc_feedback.assert_called_once_with(RC, on_dispatch=None)


def test_cleanup_preserves_wifi_marker_on_primary_error(monkeypatch):
    drone = TelloDriver()
    landing_error = RuntimeError("landing unconfirmed")
    landing_error.preserve_drone_wifi = True
    monkeypatch.setattr(drone, "close", MagicMock(side_effect=landing_error))

    with pytest.raises(ValueError, match="original") as failure:
        with drone:
            raise ValueError("original")
    assert failure.value.preserve_drone_wifi is True
    assert any("landing unconfirmed" in note for note in failure.value.__notes__)


if __name__ == "__main__":
    unittest.main()

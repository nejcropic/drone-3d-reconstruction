from io import BytesIO
import unittest
from unittest.mock import Mock, call

from PIL import Image

from drone_capture.hardware._photo import _PhotoDriver


class PhotoTests(unittest.TestCase):
    def setUp(self):
        self.backend = Mock()
        self.driver = _PhotoDriver(backend_factory=lambda: self.backend)
        buffer = BytesIO()
        Image.new("RGB", (64, 48), "red").save(buffer, format="JPEG")
        self.jpeg = buffer.getvalue()

    def deliver(self):
        self.driver._on_file(None, self.backend, self.jpeg)
        return True

    def test_original_photo_bytes_and_dimensions(self):
        self.backend.take_picture.side_effect = self.deliver
        with self.driver as drone:
            photo = drone.take_photo()
            self.assertEqual(photo.jpeg, self.jpeg)
            self.assertEqual((photo.width, photo.height), (64, 48))
        self.backend.takeoff.assert_not_called()
        self.backend.land.assert_not_called()
        self.backend.quit.assert_called_once()
        self.backend.unsubscribe.assert_has_calls([
            call(self.backend.EVENT_FILE_RECEIVED, self.driver._on_file),
            call(self.backend.EVENT_CONNECTED, self.driver._on_connection_event),
            call(self.backend.EVENT_DISCONNECTED, self.driver._on_connection_event),
        ])
        self.assertEqual(self.backend.unsubscribe.call_count, 3)

    def test_jpeg_quality_packet_high_and_low(self):
        with self.driver as drone:
            self.backend.send_packet_data.assert_called_with(0x0037, type=0x68, payload=b"\x01")
            drone.set_photo_quality("low")
            self.backend.send_packet_data.assert_called_with(0x0037, type=0x68, payload=b"\x00")
            self.assertEqual(drone.photo_quality, "low")

    def test_invalid_photo_quality(self):
        for quality in (1, "medium", None, True):
            with self.subTest(quality=quality), self.assertRaises(ValueError):
                _PhotoDriver(photo_quality=quality)

    def test_quality_send_failure_cleans_up(self):
        self.backend.send_packet_data.return_value = False
        with self.assertRaises(RuntimeError), self.driver:
            self.fail("must not enter")
        self.backend.quit.assert_called_once()

    def test_timeout_rejects_later_capture_until_reconnected(self):
        with self.driver as drone:
            with self.assertRaises(TimeoutError):
                drone.take_photo(timeout=0.001)
            self.driver._on_file(None, self.backend, self.jpeg)
            with self.assertRaises(RuntimeError):
                drone.take_photo()
        self.backend.take_picture.assert_called_once()

    def test_connection_failure_cleans_up(self):
        self.backend.wait_for_connection.side_effect = TimeoutError()
        with self.assertRaises(TimeoutError), self.driver:
            self.fail("must not enter")
        self.backend.quit.assert_called_once()

    def test_foreign_sender_is_ignored(self):
        def foreign_file():
            self.driver._on_file(None, Mock(), self.jpeg)
        self.backend.take_picture.side_effect = foreign_file
        with self.driver as drone, self.assertRaises(TimeoutError):
            drone.take_photo(timeout=0.001)

    def test_damaged_photo_is_not_returned(self):
        self.backend.take_picture.side_effect = lambda: self.driver._on_file(None, self.backend, b"bad jpeg")
        with self.driver as drone, self.assertRaises(OSError):
            drone.take_photo()


if __name__ == "__main__":
    unittest.main()

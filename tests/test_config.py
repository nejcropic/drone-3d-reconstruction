from pathlib import Path
import tempfile
import unittest

from drone_capture.config import load_capture_config, load_drone_config, load_wifi_config
from drone_capture.hardware.tello import TelloDriver


class ConfigTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "config.yaml"

    def test_shared_config_can_construct_public_driver(self):
        self.path.write_text('drone:\n  host: "192.168.10.1"\n  min_battery_percent: 50\n  photo_quality: low\n',
                             encoding="utf-8")
        driver = TelloDriver(**load_drone_config(self.path))
        self.assertEqual(driver.photo_quality, "low")
        self.assertIsNone(driver._current)

    def test_invalid_settings_rejected_before_driver_construction(self):
        for settings in ('min_battery_percent: true', 'min_battery_percent: 0', 'camera_quality: 6', 'photo_quality: 5'):
            battery = "" if settings.startswith("min_battery_percent:") else "  min_battery_percent: 50\n"
            self.path.write_text(f'drone:\n  host: "192.168.10.1"\n{battery}  {settings}\n', encoding="utf-8")
            with self.subTest(settings=settings), self.assertRaisesRegex(ValueError, settings.split(":")[0]):
                load_drone_config(self.path)

    def test_empty_yaml_is_rejected(self):
        self.path.write_text("", encoding="utf-8")
        with self.assertRaises(ValueError):
            load_wifi_config(self.path)

    def test_invalid_wifi_timeout_is_rejected(self):
        self.path.write_text('wifi:\n  enabled: true\n  ssid: TELLO\n  timeout_seconds: .nan\n', encoding="utf-8")
        with self.assertRaises(ValueError):
            load_wifi_config(self.path)

    def test_capture_mode_and_series_settings_load_separately(self):
        self.path.write_text('capture:\n  mode: video_frame\n  count: 12\n  interval_seconds: 0.5\n',
                             encoding="utf-8")
        self.assertEqual(load_capture_config(self.path),
                         {"mode": "video_frame", "count": 12, "interval_seconds": 0.5,
                          "warmup_seconds": 2.0, "readiness_timeout_seconds": 20.0, "write_mode": "inline", "post_transfer_delay_seconds": 0.0})

    def test_invalid_capture_settings_are_rejected(self):
        for capture in ("mode: other\n  count: 1\n  interval_seconds: 1",
                        "mode: photo\n  count: 0\n  interval_seconds: 1",
                        "mode: photo\n  count: 1\n  interval_seconds: .nan"):
            self.path.write_text(f"capture:\n  {capture}\n", encoding="utf-8")
            with self.subTest(capture=capture), self.assertRaises(ValueError):
                load_capture_config(self.path)

    def test_video_readiness_settings_are_validated(self):
        for warmup, timeout in ((-1, 10), (2, 2), (1, float("nan"))):
            self.path.write_text(
                f"capture:\n  mode: video_frame\n  count: 1\n  interval_seconds: 0\n"
                f"  warmup_seconds: {warmup}\n  readiness_timeout_seconds: {timeout}\n",
                encoding="utf-8")
            with self.subTest(warmup=warmup, timeout=timeout), self.assertRaises(ValueError):
                load_capture_config(self.path)

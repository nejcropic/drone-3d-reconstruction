from pathlib import Path
import tempfile
import unittest

from drone_capture.config import load_drone_config, load_wifi_config
from drone_capture.hardware.tello import TelloDriver


class ConfigTests(unittest.TestCase):
    def setUp(self):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        self.path = Path(directory.name) / "config.yaml"

    def test_shared_config_can_construct_public_driver(self):
        self.path.write_text('drone:\n  host: "192.168.10.1"\n  min_baterry: 50\n  photo_quality: low\n',
                             encoding="utf-8")
        driver = TelloDriver(**load_drone_config(self.path))
        self.assertEqual(driver.photo_quality, "low")
        self.assertIsNone(driver._current)

    def test_invalid_settings_rejected_before_driver_construction(self):
        for settings in ('min_baterry: true', 'min_baterry: 0', 'camera_quality: 6', 'photo_quality: 5'):
            battery = "" if settings.startswith("min_baterry:") else "  min_baterry: 50\n"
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

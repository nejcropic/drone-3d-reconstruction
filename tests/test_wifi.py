from pathlib import Path
import tempfile
import unittest
from unittest.mock import Mock, patch

import pytest

from drone_capture.hardware.wifi import WifiConnection, drone_wifi


class WifiTests(unittest.TestCase):
    def setUp(self):
        self.directory = tempfile.TemporaryDirectory()
        self.addCleanup(self.directory.cleanup)
        self.path = Path(self.directory.name) / "config.yaml"
        self.path.write_text('wifi:\n  enabled: true\n  ssid: TELLO-99B4A\n', encoding="utf-8")
        self.previous = WifiConnection("Home profile", "Home SSID")
        self.wifi = Mock()
        self.wifi.current.return_value = self.previous
        self.wifi.profiles.return_value = ["Home profile", "TELLO-99B4A"]
        self.wifi.select_interface.return_value = "interface"
        self.factory = Mock(return_value=self.wifi)
        self.wait = patch("drone_capture.hardware.wifi.wait_for_connection")
        self.waiter = self.wait.start()
        self.addCleanup(self.wait.stop)

    def test_switch_then_restore_original_profile(self):
        with drone_wifi(self.path, backend_factory=self.factory):
            self.wifi.connect.assert_called_once_with("interface", "TELLO-99B4A")
        self.assertEqual(self.wifi.connect.call_args_list[-1].args, ("interface", "Home profile"))
        self.wifi.close.assert_called_once()

    def test_ctrl_c_restores(self):
        with self.assertRaises(KeyboardInterrupt), drone_wifi(self.path, backend_factory=self.factory):
            raise KeyboardInterrupt()
        self.wifi.connect.assert_called_with("interface", "Home profile")
        self.wifi.close.assert_called_once()

    def test_failed_target_connection_still_restores(self):
        self.waiter.side_effect = [TimeoutError("target"), None]
        with self.assertRaises(TimeoutError), drone_wifi(self.path, backend_factory=self.factory):
            self.fail("must not enter")
        self.wifi.connect.assert_called_with("interface", "Home profile")

    def test_already_connected_does_not_disconnect(self):
        self.wifi.current.return_value = WifiConnection("Other saved profile name", "TELLO-99B4A")
        with drone_wifi(self.path, backend_factory=self.factory):
            pass
        self.wifi.connect.assert_not_called()
        self.wifi.disconnect.assert_not_called()

    def test_missing_profile_does_not_change_network(self):
        self.path.write_text('wifi:\n  enabled: true\n  ssid: TELLO-99B4A\n  profile: RequiredProfile\n', encoding="utf-8")
        self.wifi.profiles.return_value = []
        with self.assertRaisesRegex(RuntimeError, "profil"), drone_wifi(self.path, backend_factory=self.factory):
            self.fail("must not enter")
        self.wifi.connect.assert_not_called()
        self.wifi.close.assert_called_once()

    def test_unsaved_open_network_uses_temporary_connection(self):
        self.wifi.profiles.return_value = []
        with drone_wifi(self.path, backend_factory=self.factory):
            self.wifi.connect_open.assert_called_once_with("interface", "TELLO-99B4A")
        self.wifi.connect.assert_called_once_with("interface", "Home profile")

    def test_previously_disconnected_is_disconnected_on_exit(self):
        self.wifi.current.return_value = None
        with drone_wifi(self.path, backend_factory=self.factory):
            pass
        self.wifi.disconnect.assert_called_once_with("interface")

    def test_disabled_never_opens_windows_api(self):
        self.path.write_text("wifi:\n  enabled: false\n", encoding="utf-8")
        with drone_wifi(self.path, backend_factory=self.factory):
            pass
        self.factory.assert_not_called()

    def test_restore_failure_does_not_hide_original_error(self):
        self.wifi.connect.side_effect = [None, OSError("restore failed")]
        with self.assertLogs(level="ERROR"), self.assertRaisesRegex(ValueError, "original"):
            with drone_wifi(self.path, backend_factory=self.factory):
                raise ValueError("original")
        self.wifi.close.assert_called_once()

    def test_restore_failure_is_reported(self):
        self.wifi.connect.side_effect = [None, OSError("restore failed")]
        with self.assertRaisesRegex(OSError, "restore failed"), drone_wifi(self.path, backend_factory=self.factory):
            pass


def _wifi_fixture(tmp_path, monkeypatch):
    path = tmp_path / "config.yaml"
    path.write_text("wifi:\n  enabled: true\n  ssid: TELLO-99B4A\n", encoding="utf-8")
    wifi = Mock()
    wifi.current.return_value = WifiConnection("Home profile", "Home SSID")
    wifi.profiles.return_value = ["Home profile", "TELLO-99B4A"]
    wifi.select_interface.return_value = "interface"
    monkeypatch.setattr("drone_capture.hardware.wifi.wait_for_connection", Mock())
    return path, wifi


def test_close_failure_does_not_hide_body_error(tmp_path, monkeypatch, caplog):
    path, wifi = _wifi_fixture(tmp_path, monkeypatch)
    wifi.close.side_effect = OSError("close failed")

    with pytest.raises(ValueError, match="original"):
        with drone_wifi(path, backend_factory=lambda: wifi):
            raise ValueError("original")

    assert "WLAN ročice ni bilo mogoče zapreti" in caplog.text


def test_close_failure_does_not_hide_restore_failure(tmp_path, monkeypatch, caplog):
    path, wifi = _wifi_fixture(tmp_path, monkeypatch)
    wifi.connect.side_effect = [None, OSError("restore failed")]
    wifi.close.side_effect = OSError("close failed")

    with pytest.raises(OSError, match="restore failed"):
        with drone_wifi(path, backend_factory=lambda: wifi):
            pass

    assert "WLAN ročice ni bilo mogoče zapreti" in caplog.text


if __name__ == "__main__":
    unittest.main()

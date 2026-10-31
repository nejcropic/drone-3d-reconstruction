from unittest.mock import MagicMock

import pytest

from drone_capture.hardware import wifi


def test_waits_past_missing_route_and_old_home_address(monkeypatch):
    route = MagicMock()
    route.connect.side_effect = [OSError("network unreachable"), None, None]
    route.getsockname.side_effect = [("192.168.1.9", 1234), ("192.168.10.3", 1234)]
    socket = MagicMock()
    socket.__enter__.return_value = route
    monkeypatch.setattr(wifi.socket, "socket", MagicMock(return_value=socket))
    monkeypatch.setattr(wifi.time, "monotonic", lambda: 0)
    sleep = MagicMock()
    monkeypatch.setattr(wifi.time, "sleep", sleep)
    assert wifi.wait_for_drone_ipv4("192.168.10.1", 20) == "192.168.10.3"
    assert sleep.call_count == 2
    route.send.assert_not_called()
    route.sendto.assert_not_called()


def test_no_ipv4_path_times_out_before_native_session(monkeypatch):
    route = MagicMock()
    route.__enter__.return_value.connect.side_effect = OSError("network unreachable")
    monkeypatch.setattr(wifi.socket, "socket", MagicMock(return_value=route))
    monkeypatch.setattr(wifi.time, "monotonic", MagicMock(side_effect=[0, 2]))
    with pytest.raises(TimeoutError, match="IPv4"):
        wifi.wait_for_drone_ipv4("192.168.10.1", 1)

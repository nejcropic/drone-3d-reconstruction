from collections import OrderedDict
import importlib.util
import json
import struct
import threading
import time
from pathlib import Path
from types import SimpleNamespace
from unittest.mock import Mock, patch

import pytest

import tellopy
from tellopy._internal import dispatcher
from drone_capture.capture.reliability import prepare_photo_hover_output
from drone_capture.hardware._photo import create_photo_backend
from drone_capture.hardware._native_hover import _NativeHover
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import WifiConnection, drone_wifi


def test_output_preflight_refuses_existing_results_and_never_deletes_them(tmp_path):
    existing = tmp_path / "run"
    existing.mkdir()
    marker = existing / "old.jpg"
    marker.write_bytes(b"keep")
    with pytest.raises(FileExistsError):
        prepare_photo_hover_output(existing)
    assert marker.read_bytes() == b"keep"


def test_output_preflight_writability_failure_happens_before_flight(tmp_path, monkeypatch):
    original_open = Path.open

    def reject_probe(path, *args, **kwargs):
        if path.name == ".write_probe":
            raise PermissionError("simulated read-only output")
        return original_open(path, *args, **kwargs)

    monkeypatch.setattr(Path, "open", reject_probe)
    with pytest.raises(PermissionError, match="read-only"):
        prepare_photo_hover_output(tmp_path / "run")
    assert (tmp_path / "run").exists()
    assert not (tmp_path / "run" / "capture" / ".write_probe").exists()


def test_photo_hover_example_requires_explicit_takeoff_confirmation(tmp_path, monkeypatch):
    path = Path(__file__).parents[1] / "examples" / "test_speed" / "photo_hover.py"
    spec = importlib.util.spec_from_file_location("enabled_photo_hover", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "ROOT", tmp_path)
    monkeypatch.setattr(module, "CONFIG", tmp_path / "config.yaml")
    monkeypatch.setattr(module, "load_drone_config", lambda _: {
        "host": "127.0.0.1", "min_battery": 50, "camera_quality": 1,
        "photo_quality": "low",
    })
    class OfflineDriver:
        _active_operation = None
        native_landing_pending = False

        def __init__(self, **kwargs):
            self.kwargs = kwargs

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def photo_preflight_snapshot(self):
            return {"telemetry_fresh": True, "fields": {"battery_percentage": 80, "height": 0}}

        def set_photo_quality(self, quality):
            assert quality == "low"

        def native_landing_report(self):
            raise RuntimeError("no flight report without a takeoff attempt")

    from contextlib import contextmanager
    @contextmanager
    def no_wifi(_):
        yield

    monkeypatch.setattr(module, "TelloDriver", OfflineDriver)
    monkeypatch.setattr(module, "drone_wifi", no_wifi)
    monkeypatch.setattr("builtins.input", lambda _: "NO")
    module.main()
    assert list((tmp_path / "data" / "speed_tests").glob("photo_hover_*/preflight/preflight.json"))


def test_photo_hover_example_runs_requested_series_and_waits_for_landing_confirmation(tmp_path, monkeypatch):
    from contextlib import contextmanager

    path = Path(__file__).parents[1] / "examples" / "test_speed" / "photo_hover.py"
    spec = importlib.util.spec_from_file_location("simulated_photo_hover", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    monkeypatch.setattr(module, "ROOT", tmp_path)
    monkeypatch.setattr(module, "CONFIG", tmp_path / "config.yaml")
    monkeypatch.setattr(module, "load_drone_config", lambda _: {
        "host": "127.0.0.1", "min_battery": 50, "camera_quality": 1,
        "photo_quality": "low",
    })

    class SimulatedDriver:
        native_landing_pending = False

        def __init__(self, **kwargs):
            self.quality = None

        def __enter__(self):
            return self

        def __exit__(self, *args):
            return False

        def photo_preflight_snapshot(self):
            return {"telemetry_fresh": True, "fields": {"battery_percentage": 80, "height": 0}}

        def set_photo_quality(self, quality):
            self.quality = quality

        @contextmanager
        def photo_hover(self, **kwargs):
            assert kwargs == {"ground_confirmed": True, "max_seconds": 90.0,
                              "telemetry_timeout": 2.0}
            yield
            self.native_landing_pending = True
            raise RuntimeError("PRISTANEK NI POTRJEN: simulated landing confirmation")

        def native_landing_report(self):
            if not self.native_landing_pending:
                raise RuntimeError("landing report released after operator confirmation")
            return {"landing_unconfirmed": True}

        def confirm_native_landed(self):
            self.native_landing_pending = False

        def retry_native_land(self):
            return True

    def fake_series(drone, output, **kwargs):
        assert drone.quality == "low"
        assert output.name == "capture"
        assert kwargs == {
            "count": 15, "quality": "low", "interval_seconds": 1.0,
            "post_transfer_delay_seconds": 0.5, "timeout": 6.0,
            "raise_on_failure": True,
        }
        return {"successful_requests": 15, "planned_requests": 15}

    from contextlib import contextmanager
    @contextmanager
    def no_wifi(_):
        yield

    monkeypatch.setattr(module, "TelloDriver", SimulatedDriver)
    monkeypatch.setattr(module, "drone_wifi", no_wifi)
    monkeypatch.setattr(module, "run_photo_reliability_test", fake_series)
    answers = iter(("VZLET", "PRISTAL"))
    monkeypatch.setattr("builtins.input", lambda _: next(answers))
    module.main()

    run_dir = next((tmp_path / "data" / "speed_tests").glob("photo_hover_*"))
    assert json.loads((run_dir / "summary.json").read_text(encoding="utf-8"))["successful_requests"] == 15
    assert json.loads((run_dir / "flight.json").read_text(encoding="utf-8"))["landing_unconfirmed"] is True
    assert json.loads((run_dir / "landing_pending.json").read_text(encoding="utf-8"))["diagnostics"] is None


def test_public_photo_hover_api_uses_guarded_native_context_without_preemptive_block():
    from contextlib import contextmanager

    class OfflinePhotoAdapter:
        _hover = None

        @contextmanager
        def hover_for_photos(self, min_battery, **kwargs):
            assert min_battery == 50
            assert kwargs["ground_confirmed"] is True
            yield

    driver = TelloDriver()
    driver.__enter__()
    adapter = OfflinePhotoAdapter()
    driver._photo = adapter
    driver._use = lambda selected: selected
    with driver.photo_hover(ground_confirmed=True):
        assert driver._active_operation == "photo_hover"
    assert driver._active_operation is None
    assert driver._current is None


def test_native_takeoff_land_and_heartbeat_packets_use_fake_transport(monkeypatch):
    packets = []

    def offline_init(self, port=9000, **kwargs):
        self.pkt_seq_num = 0x01E4
        self._Tello__seq_num_lock = threading.Lock()
        self._Tello__pending_sends_lock = threading.Lock()
        self._Tello__pending_sends = OrderedDict()
        self._Tello__command_ack_timeout = 1.5
        self.left_x = self.left_y = self.right_x = self.right_y = 0.0
        self.fast_mode = False

    def fake_send(self, pkt):
        pkt.timestamp = time.monotonic()
        packets.append(bytes(pkt.get_buffer()))
        return True

    monkeypatch.setattr(tellopy.Tello, "__init__", offline_init)
    monkeypatch.setattr(tellopy.Tello, "send_packet", fake_send)
    backend = create_photo_backend(local_port=0)
    has_all_signal = dispatcher.signal.All in dispatcher.signals
    dispatcher.signals.setdefault(dispatcher.signal.All, [])
    try:
        assert backend.takeoff() is True
        assert backend.land() is True
        assert backend._Tello__send_stick_command() is True
        assert backend._Tello__process_packet(bytearray(packets[0]), time.monotonic()) is True
        assert backend._Tello__process_packet(bytearray(packets[1]), time.monotonic()) is True
        actual = [(struct.unpack_from("<H", packet, 5)[0],
                   struct.unpack_from("<H", packet, 7)[0], packet[4], packet[9:-2])
                  for packet in packets]
        assert [item[0] for item in actual] == [0x0054, 0x0055, 0x0050]
        assert [item[2] for item in actual] == [0x68, 0x68, 0x60]
        assert actual[0][3] == b""
        assert actual[1][3] == b"\x00"
        assert actual[2][3][:6] == bytes.fromhex("000420000108")  # neutral axes, slow mode
        assert all(sequence != 0 for _, sequence, _, _ in actual)
        tracked = backend.get_flight_command_packets()
        assert [item["command"] for item in tracked] == ["takeoff", "land", "stick"]
        assert all(item["send_result"] is True for item in tracked)
        responses = backend.get_flight_command_responses()
        assert [(item["command_id"], item["sequence_id"]) for item in responses] == [
            (0x0054, actual[0][1]), (0x0055, actual[1][1])]
        assert all(item["correlated"] and item["parser_accepted"] for item in responses)
        assert all(item["status"] == "generic_ack_semantics_unknown" for item in responses)
        assert tracked[0]["response"]["sequence_id"] == actual[0][1]
    finally:
        # This backend was constructed with an offline __init__; no socket/thread exists.
        if not has_all_signal:
            dispatcher.signals.pop(dispatcher.signal.All, None)


def test_unconfirmed_landing_preserves_native_adapter_and_wifi(tmp_path):
    config = tmp_path / "config.yaml"
    config.write_text("wifi:\n  enabled: true\n  ssid: TELLO-X\n", encoding="utf-8")
    wifi = Mock()
    wifi.select_interface.return_value = "if0"
    wifi.current.return_value = WifiConnection("Home", "Home")
    wifi.profiles.return_value = ["Home", "TELLO-X"]
    wifi.wait_for_ipv4.return_value = "192.168.10.2"
    adapter = Mock()
    driver = TelloDriver()
    failure = RuntimeError("photo failed; landing unverified")

    with patch("drone_capture.hardware.wifi.wait_for_connection"), \
            pytest.raises(RuntimeError, match="photo failed") as caught:
        with drone_wifi(config, backend_factory=lambda: wifi):
            with driver:
                driver._current = adapter
                driver._active_operation = "native_landing_unconfirmed"
                raise failure

    assert caught.value is failure
    assert failure.preserve_drone_wifi is True
    adapter.close.assert_not_called()
    wifi.connect.assert_called_once_with("if0", "TELLO-X")
    wifi.close.assert_not_called()


def test_operator_confirmation_allows_cleanup_after_physical_landing():
    adapter = Mock()
    driver = TelloDriver()
    driver.__enter__()
    driver._current = adapter
    driver._active_operation = "native_landing_unconfirmed"
    driver._photo._hover = SimpleNamespace(landing_unconfirmed=True)

    def confirm():
        driver._photo._hover = None

    driver._photo.confirm_hover_landed = confirm
    driver.confirm_native_landed()
    assert driver._active_operation is None
    driver.close()
    adapter.close.assert_called_once()


def test_explicit_close_cannot_discard_unconfirmed_landing():
    adapter = Mock()
    driver = TelloDriver()
    driver.__enter__()
    driver._current = adapter
    guard = SimpleNamespace(landing_unconfirmed=True, land=Mock(side_effect=RuntimeError("unverified")))
    driver._photo._hover = guard
    driver._active_operation = "photo_hover"

    with pytest.raises(RuntimeError, match="unverified") as caught:
        driver.close()
    assert caught.value.preserve_drone_wifi is True
    assert driver._active_operation == "native_landing_unconfirmed"
    adapter.close.assert_not_called()


def test_failure_report_write_error_does_not_replace_primary_photo_error(tmp_path, monkeypatch):
    from drone_capture.capture import reliability

    primary = TimeoutError("original photo timeout")
    monkeypatch.setattr(reliability, "write_failure_report",
                        lambda *args, **kwargs: (_ for _ in ()).throw(OSError("disk full")))
    report = reliability.write_failure_report_safely(tmp_path, primary)
    assert report["error_type"] == "TimeoutError"
    assert report["message"] == "original photo timeout"
    assert report["failure_report_error"]["message"] == "disk full"
    assert primary.failure_report_error["error_type"] == "OSError"


def test_reliability_run_preserves_photo_error_when_json_summaries_fail(tmp_path, monkeypatch):
    from drone_capture.capture import reliability
    from drone_capture.hardware.tello import PhotoCaptureTimeout

    original = PhotoCaptureTimeout("original native timeout", {"request_id": "req-1"})

    class FailedCapture:
        def set_photo_quality(self, quality):
            assert quality == "low"

        def take_photo(self, timeout):
            raise original

    monkeypatch.setattr(Path, "write_text",
                        lambda *args, **kwargs: (_ for _ in ()).throw(OSError("summary disk error")))
    with pytest.raises(PhotoCaptureTimeout, match="original native timeout") as caught:
        reliability.run_photo_reliability_test(
            FailedCapture(), tmp_path / "capture", count=1, timeout=0.1, raise_on_failure=True)
    assert caught.value is original
    assert original.failure_report_path == str(tmp_path / "capture" / "failure.json")
    assert original.diagnostics["request_id"] == "req-1"


def test_landing_diagnostics_are_appended_to_previously_saved_primary_failure(tmp_path):
    from drone_capture.capture.reliability import write_failure_report_safely

    primary = TimeoutError("original photo timeout")
    primary.diagnostics = {"failure_kind": "photo_request_without_data"}
    write_failure_report_safely(tmp_path, primary)
    landing = RuntimeError("landing send failed")
    landing.diagnostics = {"failure_kind": "native_landing_state_unverified", "land_send_result": False}

    _NativeHover._attach_landing_error(primary, landing)

    saved = json.loads((tmp_path / "failure.json").read_text(encoding="utf-8"))
    assert saved["error_type"] == "TimeoutError"
    assert saved["message"] == "original photo timeout"
    assert saved["diagnostics"]["landing"]["land_send_result"] is False
    assert saved["diagnostics"]["landing_error"] == primary.landing_error

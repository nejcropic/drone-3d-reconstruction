import struct
from io import BytesIO
import time

from PIL import Image
import pytest

from drone_capture.hardware._photo import _PhotoDriver
from drone_capture.hardware._photo_backend import (
    _observe_file_size_packet, _record_fragment_metrics, create_photo_backend,
)
from drone_capture.hardware.tello import PhotoCaptureTimeout, PhotoConnectionTimeout


class DiagnosticBackend:
    EVENT_FILE_RECEIVED = object()

    def __init__(self, failure="none"):
        self.failure = failure
        self.closed = False
        self.metrics = {}

    def subscribe(self, *args): pass
    def unsubscribe(self, *args): pass
    def connect(self): pass
    def wait_for_connection(self, timeout):
        if self.failure == "connection":
            raise TimeoutError("connect timeout")
    def send_packet_data(self, *args, **kwargs): return True
    def quit(self): self.closed = True

    def begin_photo_metrics(self, request_id, started_ns, settings):
        self.metrics = {
            "request_id": request_id, "started_ns": started_ns, "settings": settings,
            "file_notification_received": self.failure in ("partial", "announced"),
            "file_size_notifications": int(self.failure in ("partial", "announced")),
            "announcements": ([{"file_number": 7, "announced_size_bytes": 1000}]
                              if self.failure in ("partial", "announced") else []),
            "first_ns": started_ns + 500_000 if self.failure == "partial" else None,
            "last_ns": started_ns + 2_000_000 if self.failure == "partial" else None,
            "packets": 2 if self.failure == "partial" else 0,
            "duplicates": 1 if self.failure == "partial" else 0,
            "unique_received_bytes": 700 if self.failure == "partial" else 0,
            "received_packets": 3 if self.failure in ("telemetry", "stopped") else 0,
            "valid_drone_packets": 3 if self.failure == "telemetry" else 0,
            "last_packet_ns": started_ns + 1_000_000 if self.failure in ("telemetry", "stopped") else None,
            "telemetry_packets": 3 if self.failure == "telemetry" else 0,
            "last_telemetry_ns": started_ns + 1_000_000 if self.failure == "telemetry" else None,
            "receiver_thread_started": True,
            "receiver_thread_alive": self.failure != "stopped",
            "receiver_exception": ({"type": "ValueError", "message": "simulated parser error"}
                                   if self.failure == "stopped" else None),
            "outgoing_photo_command": {"command_id": 48, "sequence_id": 123, "time_ns": 0},
            "photo_command_response": None,
            "connection_events": [],
        }

    def get_photo_metrics(self): return dict(self.metrics)
    def take_picture(self): return True


def test_protocol_observer_records_file_size_and_tellopy_fragment_bitmap():
    metrics = {
        "file_notification_received": False, "file_size_notifications": 0, "announcements": [],
        "first_ns": None, "last_ns": None, "packets": 0, "duplicates": 0,
        "duplicate_fragments": 0, "seen": set(), "accepted_fragments": set(),
        "unique_received_bytes": 0,
    }
    payload = b"\x00" + (4096).to_bytes(4, "little") + (7).to_bytes(2, "little")
    packet = bytearray(9) + payload + b"\x00\x00"
    packet[5:7] = (0x62).to_bytes(2, "little")
    _observe_file_size_packet(metrics, bytes(packet), 0x62)
    _record_fragment_metrics(metrics, 7, 1, 3, 1024, 10)
    _record_fragment_metrics(metrics, 7, 1, 3, 1024, 20)
    # TelloPy marks fragment%8 in a chunk bitmap; this collides by that rule.
    _record_fragment_metrics(metrics, 7, 1, 11, 1024, 30)

    assert metrics["file_notification_received"] is True
    assert metrics["announcements"] == [{"file_number": 7, "announced_size_bytes": 4096}]
    assert metrics["packets"] == 3
    assert metrics["duplicates"] == 1
    assert metrics["duplicate_fragments"] == 2
    assert metrics["unique_received_bytes"] == 1024
    assert metrics["first_ns"] == 10 and metrics["last_ns"] == 30


@pytest.mark.parametrize("accepted", [True, False])
def test_passive_hooks_correlate_response_and_preserve_original_packet(monkeypatch, accepted):
    import tellopy

    class FakeTello:
        LOG_WARN = 1
        def __init__(self, port): self.seen_data = None
        def set_loglevel(self, level): pass
        def send_packet(self, packet): self.sent_packet = packet; return True
        def _Tello__process_packet(self, data, recv_time):
            self.seen_data = data
            return accepted

    monkeypatch.setattr(tellopy, "Tello", FakeTello)
    backend = create_photo_backend()
    started = time.perf_counter_ns()
    backend.begin_photo_metrics("req-1", started, {})

    class Packet:
        def get_buffer(self):
            raw = bytearray(11)
            raw[5:7] = (0x0030).to_bytes(2, "little")
            raw[7:9] = (123).to_bytes(2, "little")
            return raw

    command = Packet()
    assert backend.send_packet(command) is True
    assert backend.sent_packet is command
    incoming = bytearray(11)
    incoming[0] = 0xCC
    incoming[5:7] = (0x0030).to_bytes(2, "little")
    incoming[7:9] = (123).to_bytes(2, "little")
    original = bytes(incoming)
    assert backend._Tello__process_packet(original, time.monotonic()) is accepted
    metrics = backend.get_photo_metrics()
    assert backend.seen_data is original
    assert metrics["outgoing_photo_command"]["sequence_id"] == 123
    assert metrics["photo_command_response"]["correlated"] is True
    assert metrics["photo_command_response"]["parser_accepted"] is accepted
    assert metrics["photo_command_response"]["status"] == "unknown_protocol_semantics"
    from tellopy._internal.protocol import Packet as NativePacket, TELLO_CMD_FILE_DATA, TELLO_CMD_FILE_COMPLETE
    for cmd, payload in [(TELLO_CMD_FILE_DATA, struct.pack("<BHL", 1, 7, 3)),
                         (TELLO_CMD_FILE_COMPLETE, struct.pack("<HL", 7, 12000))]:
        packet = NativePacket(cmd, 0x50, payload)
        packet.fixup(124)
        assert backend.send_packet(packet) is True
        assert backend.sent_packet is packet
    backend.begin_photo_metrics("req-2", time.perf_counter_ns(), {})
    completions = backend.get_photo_metrics()["previous_file_completion"]
    assert [item["kind"] for item in completions] == ["final_data_ack", "file_complete"]
    assert all(item["send_result"] is True for item in completions)
    assert completions[-1]["file_number"] == 7



def test_interleaved_send_cannot_report_success_for_failed_photo(monkeypatch):
    import tellopy
    from tellopy._internal.protocol import Packet

    class FakeTello:
        LOG_WARN = 1

        def __init__(self, port): pass
        def set_loglevel(self, level): pass

        def send_packet(self, packet):
            if packet is photo:
                self.send_packet(other)
                return False
            return True

    monkeypatch.setattr(tellopy, "Tello", FakeTello)
    backend = create_photo_backend()
    photo, other = Packet(0x0030), Packet(0x0050)
    photo.fixup(1)
    other.fixup(2)
    backend.begin_photo_metrics("req", 0, {})
    assert backend.send_packet(photo) is False
    assert backend.get_photo_metrics()["outgoing_photo_command"]["send_result"] is False


def test_timeout_without_file_data_is_structured_and_timeout_compatible():
    backend = DiagnosticBackend()
    driver = _PhotoDriver(photo_quality="low", backend_factory=lambda: backend)
    with pytest.raises(TimeoutError) as caught:
        with driver as opened:
            opened.take_photo(timeout=0.005)

    error = caught.value
    assert isinstance(error, PhotoCaptureTimeout)
    assert error.diagnostics["failure_kind"] == "photo_request_without_data"
    assert error.diagnostics["request_id"] == "native-photo-0001"
    assert error.diagnostics["settings"]["photo_quality"] == "low"
    assert error.diagnostics["waited_seconds"] >= 0.004
    assert error.diagnostics["elapsed_seconds"] >= error.diagnostics["waited_seconds"]
    assert error.diagnostics["file_notification_received"] is False
    assert error.diagnostics["announced_file_size_bytes"] is None
    assert error.diagnostics["first_fragment_seconds"] is None
    assert error.diagnostics["missing_bytes"] is None
    assert error.diagnostics["photo_command_confirmation"] == "not_observed_or_not_correlatable"
    assert backend.closed


def test_timeout_with_live_telemetry_reports_symptoms_without_claiming_cause():
    backend = DiagnosticBackend(failure="telemetry")
    driver = _PhotoDriver(backend_factory=lambda: backend)
    with pytest.raises(PhotoCaptureTimeout) as caught:
        with driver as opened:
            opened.take_photo(timeout=0.005)
    details = caught.value.diagnostics
    assert details["telemetry_packets"] == 3
    assert details["valid_drone_packets"] == 3
    assert "telemetry_received_during_request" in details["observations"]
    assert details["receiver_thread_alive_at_timeout"] is True


def test_timeout_without_new_traffic_reports_no_valid_packets():
    backend = DiagnosticBackend()
    driver = _PhotoDriver(backend_factory=lambda: backend)
    with pytest.raises(PhotoCaptureTimeout) as caught:
        with driver as opened:
            opened.take_photo(timeout=0.005)
    details = caught.value.diagnostics
    assert details["received_network_packets"] == 0
    assert details["valid_drone_packets"] == 0
    assert "no_valid_drone_packets_during_request" in details["observations"]


def test_timeout_reports_stopped_receiver_and_exception():
    backend = DiagnosticBackend(failure="stopped")
    driver = _PhotoDriver(backend_factory=lambda: backend)
    with pytest.raises(PhotoCaptureTimeout) as caught:
        with driver as opened:
            opened.take_photo(timeout=0.005)
    details = caught.value.diagnostics
    assert details["receiver_thread_alive_at_timeout"] is False
    assert details["receiver_exception"]["type"] == "ValueError"
    assert "receiver_thread_stopped" in details["observations"]
    assert "receiver_thread_exception_observed" in details["observations"]


def test_partial_transfer_reports_fragment_timing_size_and_unknown_gaps():
    backend = DiagnosticBackend(failure="partial")
    driver = _PhotoDriver(photo_quality="high", backend_factory=lambda: backend)
    with pytest.raises(PhotoCaptureTimeout) as caught:
        with driver as opened:
            opened.take_photo(timeout=0.01)

    details = caught.value.diagnostics
    assert details["failure_kind"] == "photo_transfer_incomplete"
    assert details["file_notification_received"] is True
    assert details["announced_file_size_bytes"] == 1000
    assert details["total_fragments"] == 2
    assert details["duplicate_fragments"] == 1
    assert details["unique_received_bytes"] == 700
    assert details["first_fragment_seconds"] == pytest.approx(0.0005)
    assert details["last_fragment_seconds"] == pytest.approx(0.002)
    assert details["last_fragment_before_timeout_seconds"] > 0
    assert details["missing_fragments"] is None
    assert details["missing_bytes"] is None
    assert "ne izpostavi" in details["missing_data_reason"]


def test_file_size_notification_without_fragments_has_separate_failure_kind():
    backend = DiagnosticBackend(failure="announced")
    driver = _PhotoDriver(photo_quality="low", backend_factory=lambda: backend)
    with pytest.raises(PhotoCaptureTimeout) as caught:
        with driver as opened:
            opened.take_photo(timeout=0.005)

    assert caught.value.diagnostics["failure_kind"] == "file_announced_without_fragments"
    assert caught.value.diagnostics["announced_file_size_bytes"] == 1000
    assert caught.value.diagnostics["total_fragments"] == 0


def test_native_connection_timeout_has_separate_phase_and_closes_backend():
    backend = DiagnosticBackend(failure="connection")
    driver = _PhotoDriver(backend_factory=lambda: backend)
    with pytest.raises(PhotoConnectionTimeout) as caught:
        driver.__enter__()

    assert isinstance(caught.value, TimeoutError)
    assert caught.value.diagnostics["failure_kind"] == "native_connection_timeout"
    assert caught.value.diagnostics["phase"] == "connection"
    assert caught.value.diagnostics["file_notification_received"] is None
    assert backend.closed


def test_successful_capture_still_returns_original_jpeg_and_request_id():
    image_data = BytesIO()
    Image.new("RGB", (16, 12), "blue").save(image_data, format="JPEG")
    jpeg = image_data.getvalue()
    backend = DiagnosticBackend()
    driver = _PhotoDriver(backend_factory=lambda: backend)
    backend.take_picture = lambda: driver._on_file(None, backend, jpeg)

    with driver as opened:
        photo = opened.take_photo(timeout=0.1)

    assert photo.jpeg == jpeg
    assert (photo.width, photo.height) == (16, 12)
    assert photo.request_id == "native-photo-0001"


def test_flight_guard_abort_keeps_current_photo_transport_diagnostics():
    backend = DiagnosticBackend()
    driver = _PhotoDriver(backend_factory=lambda: backend)

    class Guard:
        def check(self):
            raise RuntimeError("telemetry stale")

    driver._hover = Guard()
    with driver:
        with pytest.raises(RuntimeError, match="telemetry stale") as caught:
            driver.take_photo(timeout=1)
    assert caught.value.diagnostics["failure_kind"] == "photo_aborted_by_native_flight_guard"
    assert caught.value.diagnostics["flight_guard_error"] == "telemetry stale"
    assert caught.value.diagnostics["request_id"] == "native-photo-0001"

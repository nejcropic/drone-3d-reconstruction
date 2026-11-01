import csv
import json
from io import BytesIO
from types import SimpleNamespace

from PIL import Image

from drone_capture.capture.reliability import run_photo_reliability_test
from drone_capture.hardware.tello import PhotoCaptureTimeout


def test_failure_report_serializes_protocol_state_and_displays_disconnect(tmp_path):
    from drone_capture.capture.reliability import write_failure_report, format_timeout_observations

    class State:
        def __repr__(self):
            return "State(disconnected)"

    error = PhotoCaptureTimeout("lost", {
        "failure_kind": "photo_request_without_data",
        "connection_events_during_request": [{"event": "disconnected", "state": State()}],
    })
    report = write_failure_report(tmp_path, error)
    assert json.loads((tmp_path / "failure.json").read_text(encoding="utf-8")) == report
    assert any("odklopa" in line for line in format_timeout_observations(report))
    assert write_failure_report(tmp_path, error) == report


def test_failure_report_adds_landing_failure_without_replacing_photo_diagnostics(tmp_path):
    from drone_capture.capture.reliability import write_failure_report

    original = PhotoCaptureTimeout("photo timeout", {
        "failure_kind": "photo_request_without_data", "request_id": "native-photo-9",
    })
    report = write_failure_report(tmp_path, original)
    interruption = RuntimeError("Zajem prekinjen; pristanek sledi.")
    interruption.landing_error = "Pristanek NI potrjen."
    updated = write_failure_report(tmp_path, interruption, context={"phase": "cleanup"})

    assert updated["diagnostics"]["failure_kind"] == original.diagnostics["failure_kind"]
    assert updated["diagnostics"]["request_id"] == original.diagnostics["request_id"]
    assert updated["diagnostics"]["landing_error"] == "Pristanek NI potrjen."
    assert updated["secondary_errors"][0]["landing_error"] == "Pristanek NI potrjen."
    assert updated["failure_kind"] == report["failure_kind"]


def test_reliability_run_keeps_successful_jpeg_and_reports_first_timeout(tmp_path):
    buffer = BytesIO()
    Image.new("RGB", (24, 16), "green").save(buffer, format="JPEG")
    jpeg = buffer.getvalue()

    class Drone:
        calls = 0
        output = None

        def __enter__(self): return self

        def __exit__(self, exc_type, exc, traceback):
            assert (self.output / "failure.json").is_file()
            assert len(list(csv.DictReader((self.output / "measurements.csv").open()))) == 1
            failure = json.loads((self.output / "failure.json").read_text(encoding="utf-8"))
            assert failure["diagnostics"]["telemetry_packets"] == 2
            assert failure["diagnostics"]["receiver_thread_alive_at_timeout"] is True

        def set_photo_quality(self, quality):
            assert quality == "low"

        def take_photo(self, timeout):
            self.calls += 1
            if self.calls == 2:
                raise PhotoCaptureTimeout("partial", {
                    "failure_kind": "photo_transfer_incomplete", "request_id": "native-photo-0002",
                    "elapsed_seconds": timeout, "unique_received_bytes": 128,
                    "telemetry_packets": 2, "receiver_thread_alive_at_timeout": True,
                })
            return SimpleNamespace(jpeg=jpeg, request_id="native-photo-0001",
                                   first_data_seconds=0.2, data_transfer_seconds=0.7,
                                   validation_seconds=0.01, data_packets=5,
                                   duplicate_packets=0)

    output = tmp_path / "run"
    drone = Drone()
    drone.output = output
    with drone:
        summary = run_photo_reliability_test(drone, output, count=15, interval_seconds=0)

    assert drone.calls == 2  # No retry after a native transfer timeout.
    assert summary["successful_requests"] == 1
    assert summary["failure_kind"] == "photo_transfer_incomplete"
    rows = list(csv.DictReader((output / "measurements.csv").open(encoding="utf-8")))
    assert len(rows) == 1
    assert (output / rows[0]["filename"]).read_bytes() == jpeg
    failure = json.loads((output / "failure.json").read_text(encoding="utf-8"))
    assert failure["diagnostics"]["unique_received_bytes"] == 128
    assert failure["context"]["successful_requests"] == 1
    assert json.loads((output / "summary.json").read_text(encoding="utf-8"))["successful_requests"] == 1

import csv
import json
from io import BytesIO
from types import SimpleNamespace

from PIL import Image
import pytest

from drone_capture.capture.speed import run_photo_speed_test
from drone_capture.hardware.tello import PhotoCaptureTimeout


def test_speed_matrix_preserves_jpeg_and_recommends_each_quality(tmp_path):
    buffer = BytesIO()
    Image.new("RGB", (24, 16), "red").save(buffer, format="JPEG")
    jpeg = buffer.getvalue()

    class Drone:
        def set_photo_quality(self, quality):
            self.quality = quality

        def take_photo(self, timeout):
            return SimpleNamespace(jpeg=jpeg)

    output = tmp_path / "speed"
    summary, recommendations = run_photo_speed_test(
        Drone(), output, intervals=(0,), repeats=1, count=2)
    assert len(summary) == 4
    assert set(recommendations) == {"low", "high"}
    rows = list(csv.DictReader((output / "measurements.csv").open()))
    assert len(rows) == 8
    assert all((output / row["filename"]).read_bytes() == jpeg for row in rows)
    assert all(float(row["quantization_mean"]) > 0 for row in rows)
    assert (output / "recommended.yaml").exists()


def test_speed_timeout_preserves_pending_row_and_does_not_retry(tmp_path):
    buffer = BytesIO()
    Image.new("RGB", (24, 16)).save(buffer, format="JPEG")

    class Drone:
        calls = 0
        output = None

        def __enter__(self): return self

        def __exit__(self, exc_type, exc, traceback):
            assert (self.output / "failure.json").is_file()

        def set_photo_quality(self, quality):
            pass

        def take_photo(self, timeout):
            self.calls += 1
            if self.calls == 3:  # warmup, successful photo, failed photo
                raise PhotoCaptureTimeout("lost", {
                    "failure_kind": "photo_transfer_incomplete",
                    "request_id": "native-photo-0003", "unique_received_bytes": 64,
                })
            return SimpleNamespace(jpeg=buffer.getvalue())

    drone = Drone()
    output = tmp_path / "failed"
    drone.output = output
    with pytest.raises(TimeoutError), drone:
        run_photo_speed_test(drone, output, qualities=("low",), intervals=(0,),
                             write_modes=("background",), repeats=1, count=2)
    assert drone.calls == 3
    rows = list(csv.DictReader((output / "measurements.csv").open()))
    assert len(rows) == 1
    failure = json.loads((output / "failure.json").read_text(encoding="utf-8"))
    assert failure["diagnostics"]["request_id"] == "native-photo-0003"
    assert failure["context"]["successful_requests"] == 1
    assert not (output / "recommended.yaml").exists()

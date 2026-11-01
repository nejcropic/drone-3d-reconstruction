import csv
from io import BytesIO
from types import SimpleNamespace

from PIL import Image
import pytest

from drone_capture.capture.speed import run_photo_speed_test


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

        def set_photo_quality(self, quality):
            pass

        def take_photo(self, timeout):
            self.calls += 1
            if self.calls == 3:  # warmup, successful photo, failed photo
                raise TimeoutError("lost")
            return SimpleNamespace(jpeg=buffer.getvalue())

    drone = Drone()
    output = tmp_path / "failed"
    with pytest.raises(TimeoutError):
        run_photo_speed_test(drone, output, qualities=("low",), intervals=(0,),
                             write_modes=("background",), repeats=1, count=2)
    assert drone.calls == 3
    rows = list(csv.DictReader((output / "measurements.csv").open()))
    assert len(rows) == 1
    assert not (output / "recommended.yaml").exists()

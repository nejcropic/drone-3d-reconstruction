from types import SimpleNamespace
from unittest.mock import MagicMock, Mock
import csv

import numpy as np
from PIL import Image
import pytest

from drone_capture.capture import capture_series


def test_photo_series_preserves_original_jpeg_bytes_and_records_quality(tmp_path):
    drone = Mock()
    drone.photo_quality = "low"
    drone.take_photo.return_value = SimpleNamespace(jpeg=b"original jpeg", width=2592,
                                                    height=1936, transfer_seconds=1.25)
    output = tmp_path / "session"
    results = capture_series(drone, output, count=2, interval_seconds=0, photo_quality="low",
                             warmup_seconds=-1, readiness_timeout_seconds=0)
    assert [item.mode for item in results] == ["photo", "photo"]
    assert all(item.requested_photo_quality == "low" for item in results)
    assert all((output / item.filename).read_bytes() == b"original jpeg" for item in results)
    with (output / "capture_metadata.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert [row["requested_photo_quality"] for row in rows] == ["low", "low"]
    assert all(row["capture_mode"] == "photo" for row in rows)
    assert all(float(row["capture_duration_seconds"]) == 1.25 for row in rows)
    drone.set_photo_quality.assert_not_called()
    drone.status.assert_not_called()  # Do not switch to SDK during native capture.
    drone.flight.assert_not_called()


def test_failure_preserves_completed_images_and_rows(tmp_path):
    drone = Mock()
    drone.take_photo.side_effect = [SimpleNamespace(jpeg=b"first", width=10, height=10, transfer_seconds=1),
                                    TimeoutError("photo lost")]
    output = tmp_path / "session"
    with pytest.raises(TimeoutError):
        capture_series(drone, output, count=2, interval_seconds=0)
    assert len(list(output.glob("*.jpg"))) == 1
    with (output / "capture_metadata.csv").open(newline="", encoding="utf-8") as stream:
        assert len(list(csv.DictReader(stream))) == 1


@pytest.mark.parametrize("kwargs", [{"interval_seconds": float("nan")}, {"interval_seconds": -1},
                                    {"timeout_seconds": 0}, {"count": 0}])
def test_invalid_series_never_calls_driver(tmp_path, kwargs):
    drone = Mock()
    with pytest.raises(ValueError):
        capture_series(drone, tmp_path / "session", **kwargs)
    assert not drone.mock_calls


def test_existing_session_is_not_overwritten(tmp_path):
    with pytest.raises(FileExistsError):
        capture_series(Mock(), tmp_path, count=1)


def test_video_frame_waits_for_real_frame_and_saves_full_resolution_png(tmp_path):
    placeholder = np.zeros((300, 400, 3), dtype=np.uint8)
    actual = np.zeros((720, 960, 3), dtype=np.uint8)
    actual[:, :, 0] = 200
    class Reader:
        def __init__(self):
            self.frames = [placeholder, actual, actual.copy(), actual.copy()]
            self.index = 0

        @property
        def frame(self):
            frame = self.frames[min(self.index, len(self.frames) - 1)]
            self.index += 1
            return frame

    reader = Reader()
    drone = Mock()
    camera = MagicMock()
    camera.return_value.__enter__.return_value = reader
    drone.camera = camera
    output = tmp_path / "video-session"

    results = capture_series(drone, output, mode="video_frame", count=1, interval_seconds=0,
                             warmup_seconds=0, readiness_timeout_seconds=0.1)
    assert results[0].mode == "video_frame"
    assert results[0].requested_photo_quality == "not_applicable"
    assert results[0].width == 960 and results[0].height == 720
    image_path = output / results[0].filename
    with Image.open(image_path) as image:
        assert image.format == "PNG"
        assert image.size == (960, 720)
        assert image.getpixel((0, 0)) == (200, 0, 0)
    drone.take_photo.assert_not_called()
    drone.set_photo_quality.assert_not_called()


def test_video_warmup_waits_for_new_decoded_frames_and_reports_times(tmp_path, monkeypatch):
    import drone_capture.capture.series as series

    clock = [0.0]
    monkeypatch.setattr(series.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(series.time, "sleep", lambda seconds: clock.__setitem__(0, clock[0] + seconds))
    pixels = np.full((720, 960, 3), 42, dtype=np.uint8)

    class Reader:
        @property
        def frame(self):
            # Same pixel content, but a fresh object stands for each decoder output.
            return pixels.copy()

    drone = Mock()
    camera = MagicMock()
    camera.return_value.__enter__.return_value = Reader()
    drone.camera = camera
    results = capture_series(drone, tmp_path / "warmed", mode="video_frame", count=1,
                             interval_seconds=0, warmup_seconds=0.04,
                             readiness_timeout_seconds=0.2)

    assert results[0].warmup_duration_seconds >= 0.04
    assert results[0].series_capture_duration_seconds >= 0
    assert results[0].width == 960 and results[0].height == 720


def test_video_readiness_timeout_closes_camera_without_saving(tmp_path):
    from contextlib import contextmanager

    # A valid-size cached object must not satisfy readiness unless the decoder
    # replaces it with a newly decoded frame.
    cached_frame = np.zeros((720, 960, 3), dtype=np.uint8)
    reader = Mock()
    reader.frame = cached_frame
    drone = Mock()
    closed = Mock()

    @contextmanager
    def camera():
        try:
            yield reader
        finally:
            closed()

    drone.camera = camera
    output = tmp_path / "not-ready"
    with pytest.raises(TimeoutError, match="pripravljen"):
        capture_series(drone, output, mode="video_frame", count=1, interval_seconds=0,
                       warmup_seconds=0, readiness_timeout_seconds=0.04)

    closed.assert_called_once()
    assert not list(output.glob("*.png"))

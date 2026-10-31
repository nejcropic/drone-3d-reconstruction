from types import SimpleNamespace
from unittest.mock import Mock
import csv

import pytest

from drone_capture.automated_capture import capture_series


def test_series_preserves_bytes_and_records_both_qualities(tmp_path):
    drone = Mock()
    drone.take_photo.return_value = SimpleNamespace(jpeg=b"original jpeg", width=2592,
                                                    height=1936, transfer_seconds=1.25)
    output = tmp_path / "session"
    results = capture_series(drone, output, count=2, interval_seconds=0)
    assert [item.quality for item in results] == ["high", "high", "low", "low"]
    assert all((output / item.filename).read_bytes() == b"original jpeg" for item in results)
    with (output / "capture_metadata.csv").open(newline="", encoding="utf-8") as stream:
        rows = list(csv.DictReader(stream))
    assert [row["requested_quality"] for row in rows] == [item.quality for item in results]
    assert all(float(row["transfer_seconds"]) == 1.25 for row in rows)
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

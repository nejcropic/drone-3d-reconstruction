from threading import Event
from types import SimpleNamespace

import pytest

from drone_capture.capture import BackgroundCapture, capture_series


def test_photo_interval_is_start_spacing_without_catchup(tmp_path, monkeypatch):
    import drone_capture.capture.series as series
    clock = [0.0]
    starts = []
    monkeypatch.setattr(series.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(series.time, "sleep", lambda delay: clock.__setitem__(0, clock[0] + delay))

    class Drone:
        photo_quality = "low"

        def take_photo(self, timeout):
            starts.append(clock[0])
            clock[0] += [0.25, 2.0, 0.25][len(starts) - 1]
            return SimpleNamespace(jpeg=b"jpeg", width=10, height=10, transfer_seconds=0.25)

    results = capture_series(Drone(), tmp_path / "spacing", count=3, interval_seconds=1)
    assert starts == [0.0, 1.0, 3.0]
    assert results[0].series_capture_duration_seconds == 3.25


def test_background_stop_finishes_inflight_photo_and_preserves_file(tmp_path):
    entered, release = Event(), Event()

    class Drone:
        photo_quality = "low"

        def take_photo(self, timeout):
            entered.set()
            assert release.wait(2)
            return SimpleNamespace(jpeg=b"original", width=10, height=10, transfer_seconds=0.1)

    output = tmp_path / "background"
    job = BackgroundCapture(Drone(), output, count=10, interval_seconds=100)
    assert not output.exists()  # Constructor has no side effects.
    try:
        with job:
            assert entered.wait(2)
            assert not job.done
            job.stop()
            release.set()
            results = job.wait(2)
    finally:
        release.set()
    assert len(results) == 1
    assert (output / results[0].filename).read_bytes() == b"original"
    assert job.done


def test_background_error_propagates_before_drone_cleanup(tmp_path):
    class Drone:
        photo_quality = "low"

        def take_photo(self, timeout):
            raise TimeoutError("photo lost")

    job = BackgroundCapture(Drone(), tmp_path / "failure", count=1)
    with pytest.raises(TimeoutError, match="photo lost"):
        with job:
            job.wait(2)
    assert job.done

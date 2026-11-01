from types import SimpleNamespace

import pytest

from drone_capture.capture.reliability import run_photo_reliability_test, run_photo_cooldown_test


@pytest.mark.parametrize("delay,expected", [(0, [0, 2, 4]), (0.25, [0, 2.25, 4.5]),
                                           (0.5, [0, 2.5, 5])])
def test_pause_is_after_completion_not_request_start(tmp_path, monkeypatch, delay, expected):
    import drone_capture.capture.reliability as module
    clock = [0.0]
    starts = []
    monkeypatch.setattr(module.time, "monotonic", lambda: clock[0])
    monkeypatch.setattr(module.time, "sleep", lambda seconds: clock.__setitem__(0, clock[0] + seconds))

    class Drone:
        def set_photo_quality(self, quality): pass

        def take_photo(self, timeout):
            starts.append(clock[0])
            clock[0] += 2
            return SimpleNamespace(jpeg=b"unchanged")

    summary = run_photo_reliability_test(Drone(), tmp_path / "run", count=3,
                                         post_transfer_delay_seconds=delay)
    assert starts == expected
    assert summary["successful_requests"] == 3
    assert summary["post_transfer_delay_seconds"] == delay


def test_cooldown_matrix_stops_after_first_failure(tmp_path):
    class Drone:
        calls = 0

        def set_photo_quality(self, quality): pass

        def take_photo(self, timeout):
            self.calls += 1
            raise TimeoutError("no data")

    drone = Drone()
    output = tmp_path / "matrix"
    summaries = run_photo_cooldown_test(drone, output)
    assert drone.calls == 1
    assert len(summaries) == 1
    assert (output / "block_01_delay_0.5" / "failure.json").exists()
    assert not (output / "block_02_delay_0.25").exists()

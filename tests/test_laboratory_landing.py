import importlib.util
import json
from pathlib import Path
from types import SimpleNamespace

import pytest

from drone_capture.hardware._native_hover import _NativeHover
from drone_capture.hardware.tello import TelloDriver


def test_laboratory_landing_repeats_bounded_and_never_auto_confirms(monkeypatch, clock):
    import drone_capture.hardware._native_hover as module
    calls = []
    monkeypatch.setattr(module, "time", clock)
    guard = _NativeHover(SimpleNamespace(land=lambda: calls.append(clock.monotonic()) or True), 50)
    guard._takeoff_attempted = True
    guard._laboratory_landing_retries = True
    guard.LAND_TIMEOUT = 3
    with pytest.raises(RuntimeError, match="PRISTANEK NI POTRJEN"):
        guard.land()
    assert 3 <= len(calls) <= 4
    assert calls[0] == 0
    assert all(b - a >= 1 for a, b in zip(calls, calls[1:]))
    assert guard.landing_unconfirmed


def test_laboratory_requires_operator_confirmation_before_connection():
    drone = TelloDriver()
    with pytest.raises(ValueError, match="Operater"):
        with drone.laboratory_hover():
            pytest.fail("No operator confirmation")
    assert drone._current is None


def test_operator_recovery_keeps_session_until_physical_confirmation(tmp_path, monkeypatch):
    path = Path(__file__).parents[1] / "examples/test_speed/native_hover_landing.py"
    spec = importlib.util.spec_from_file_location("lab_landing_example", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    commands = iter(["LAND", "not confirmed", "PRISTAL"])
    monkeypatch.setattr("builtins.input", lambda prompt: next(commands))

    class Drone:
        native_landing_pending = True
        lands = 0
        samples = 0

        def native_landing_report(self):
            assert self.native_landing_pending
            self.samples += 1
            return {"pending": True, "samples": self.samples}

        def retry_native_land(self):
            assert self.native_landing_pending
            self.lands += 1
            return True

        def confirm_native_landed(self):
            self.native_landing_pending = False

    drone = Drone()
    module.handle_retained_landing(drone, tmp_path)
    assert drone.lands == 1
    assert not drone.native_landing_pending
    assert (tmp_path / "flight.json").exists()
    assert json.loads((tmp_path / "flight.json").read_text())["samples"] == 4


def test_report_failure_and_interrupt_keep_operator_in_control(tmp_path, monkeypatch):
    from drone_capture.ui import landing

    events = []
    drone = SimpleNamespace(native_landing_pending=True, retry_native_land=lambda: events.append("land"))

    def report():
        raise OSError("disk full")

    def confirm():
        events.append("confirmed")
        drone.native_landing_pending = False

    def answer(prompt):
        if not events:
            raise KeyboardInterrupt
        return "PRISTAL"

    drone.native_landing_report = report
    drone.confirm_native_landed = confirm
    monkeypatch.setattr("builtins.input", answer)
    monkeypatch.setattr(landing.time, "sleep", lambda seconds: None)
    landing.handle_retained_landing(drone, tmp_path)
    assert events == ["land", "confirmed"]

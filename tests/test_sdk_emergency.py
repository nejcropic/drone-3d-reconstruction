from unittest.mock import Mock

import pytest

from drone_capture.hardware._sdk import _SdkDriver
from drone_capture.hardware.tello import TelloDriver
from drone_capture.models import RC
from drone_capture.ui import sdk_recovery


def setup_driver():
    backend = Mock()
    backend.query_battery.return_value = 90
    backend.get_current_state.return_value = {}
    drone = TelloDriver()
    drone._sdk = _SdkDriver(backend_factory=lambda host: backend)
    return drone, backend


def test_manual_emergency_latches_and_retains_connection():
    drone, backend = setup_driver()
    with drone:
        with pytest.raises(RuntimeError, match="NI potrjen"):
            with drone.flight():
                drone.emergency_stop()
                with pytest.raises(RuntimeError):
                    drone.pulse(RC(lr=1), .1)
        assert drone.sdk_landing_pending
        backend.emergency.assert_called_once_with()
        backend.land.assert_not_called()
        backend.send_rc_control.assert_not_called()
        backend.end.assert_not_called()
        with pytest.raises(RuntimeError) as error:
            drone.close()
        assert error.value.preserve_drone_wifi is True
        with pytest.raises(RuntimeError):
            with drone.flight():
                pass
        drone.confirm_sdk_landed()
        assert not drone.sdk_landing_pending
        with pytest.raises(RuntimeError):
            with drone.flight():
                pass
    backend.end.assert_called_once_with()
    backend.takeoff.assert_called_once_with()


def test_unconfirmed_land_keeps_transport_for_operator():
    drone, backend = setup_driver()
    backend.land.side_effect = TimeoutError("lost ACK")
    with drone:
        with pytest.raises(RuntimeError, match="NI potrjen"):
            with drone.flight():
                pass
        assert drone.sdk_landing_pending
        assert backend.land.call_count == 2
        backend.emergency.assert_not_called()
        backend.end.assert_not_called()
        drone.emergency_stop()
        backend.emergency.assert_called_once_with()
        backend.land.side_effect = None
        drone.land()
        assert drone.sdk_landing_pending
        drone.confirm_sdk_landed()
    backend.end.assert_called_once_with()


def test_emergency_send_failure_does_not_clear_guard():
    drone, backend = setup_driver()
    backend.emergency.side_effect = OSError("network lost")
    with drone:
        with pytest.raises(OSError, match="network lost") as error:
            with drone.flight():
                drone.emergency_stop()
        assert error.value.preserve_drone_wifi is True
        assert drone.sdk_landing_pending
        backend.end.assert_not_called()
        drone.confirm_sdk_landed()


def test_normal_landing_unchanged():
    drone, backend = setup_driver()
    with drone, drone.flight():
        pass
    backend.land.assert_called_once_with()
    backend.end.assert_called_once_with()
    backend.emergency.assert_not_called()


def test_interrupt_during_zero_still_attempts_land():
    drone, backend = setup_driver()
    backend.send_rc_control.side_effect = KeyboardInterrupt
    with pytest.raises(KeyboardInterrupt), drone, drone.flight():
        pass
    backend.land.assert_called_once_with()
    backend.emergency.assert_not_called()
    backend.end.assert_called_once_with()


def test_emergency_does_not_connect_or_switch_protocol():
    drone, backend = setup_driver()
    with drone:
        with pytest.raises(RuntimeError):
            drone.emergency_stop()
        backend.connect.assert_not_called()
        drone.status()
        with pytest.raises(RuntimeError):
            drone.emergency_stop()
    backend.emergency.assert_not_called()


def test_recovery_requires_explicit_command(monkeypatch):
    drone, backend = setup_driver()
    backend.land.side_effect = TimeoutError("lost ACK")
    with drone:
        with pytest.raises(RuntimeError):
            with drone.flight():
                pass
        answers = iter(["", "emergency", "EMERGENCY", "PRISTAL"])
        monkeypatch.setattr("builtins.input", lambda prompt: next(answers))
        sdk_recovery.handle_sdk_landing(drone)
        backend.emergency.assert_called_once_with()
        assert not drone.sdk_landing_pending


def test_recovery_context_handles_interrupted_input_before_cleanup(monkeypatch):
    drone, backend = setup_driver()
    backend.land.side_effect = TimeoutError("lost ACK")
    answers = iter([EOFError(), KeyboardInterrupt(), "PRISTAL"])

    def answer(prompt):
        backend.end.assert_not_called()
        command = next(answers)
        if isinstance(command, BaseException):
            raise command
        return command

    monkeypatch.setattr("builtins.input", answer)
    monkeypatch.setattr(sdk_recovery.time, "sleep", lambda _: None)
    with pytest.raises(ValueError, match="primary") as error, drone:
        with sdk_recovery.recover_sdk_landing(drone), drone.flight():
            raise ValueError("primary")
    assert error.value.preserve_drone_wifi is False
    backend.end.assert_called_once_with()
    backend.emergency.assert_not_called()

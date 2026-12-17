import unittest
from unittest.mock import Mock

import pytest

from drone_capture.models import RC
from drone_capture.hardware._sdk import _SdkDriver


class FakeTello:
    def __init__(self):
        self.events = []
        self.battery = 75
        self.takeoff_error = None
        self.land_failures = 0
        self.zero_fails = False
        self.connect_error = None

    def connect(self, wait_for_state=True):
        self.events.append(("connect", wait_for_state))
        if self.connect_error:
            raise self.connect_error

    def query_battery(self):
        self.events.append("battery?")
        return self.battery

    def get_current_state(self):
        return {"bat": self.battery, "h": 0}

    def takeoff(self):
        self.events.append("takeoff")
        if self.takeoff_error:
            raise self.takeoff_error

    def land(self):
        self.events.append("land")
        if self.land_failures:
            self.land_failures -= 1
            raise TimeoutError("lost land ACK")

    def send_rc_control(self, *channels):
        self.events.append(channels)
        if self.zero_fails and not any(channels):
            raise OSError("zero failed")

    def end(self):
        self.events.append("end")


class DriverTests(unittest.TestCase):
    def setUp(self):
        self.backend = FakeTello()
        self.now = 0.0
        self.driver = _SdkDriver(backend_factory=lambda host: self.backend,
                                  clock=lambda: self.now, sleep=self.sleep)

    def sleep(self, seconds):
        self.now += seconds

    def setup_camera(self):
        reader = Mock()
        self.backend.set_video_resolution = Mock()
        self.backend.set_video_bitrate = Mock()
        self.backend.streamon = lambda: self.backend.events.append("streamon")
        self.backend.streamoff = lambda: self.backend.events.append("streamoff")
        self.backend.get_frame_read = lambda: reader
        return reader

    def test_camera_quality_profiles(self):
        self.setup_camera()
        expected = [5, 4, 3, 2, 1]
        with self.driver as d:
            for quality, bitrate in enumerate(expected, 1):
                d.set_camera_quality(quality)
                self.backend.set_video_resolution.assert_not_called()
                self.backend.set_video_bitrate.assert_called_with(bitrate)

    def test_invalid_camera_quality(self):
        for value in (0, 6, True, 1.5, "1"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                _SdkDriver(camera_quality=value)

    def test_unsupported_bitrate_still_starts_camera_with_warning(self):
        self.setup_camera()
        self.backend.set_video_bitrate.side_effect = RuntimeError("unknown command: setbitrate")
        with self.assertLogs(level="WARNING"), self.driver as d, d.camera():
            pass
        self.assertIn("streamon", self.backend.events)

    def test_bitrate_timeout_does_not_start_camera(self):
        self.setup_camera()
        self.backend.set_video_bitrate.side_effect = TimeoutError("no response")
        with self.assertRaisesRegex(RuntimeError, "no response"), self.driver as d, d.camera():
            self.fail("must not start")
        self.assertNotIn("streamon", self.backend.events)

    def test_camera_does_not_fly_and_cleans_up(self):
        reader = self.setup_camera()
        with self.driver as d, d.camera() as actual:
            self.assertIs(actual, reader)
        self.assertEqual(self.backend.events, [("connect", True), "streamon", "streamoff", "end"])
        self.backend.set_video_resolution.assert_not_called()
        self.backend.set_video_bitrate.assert_called_once_with(5)
        reader.stop.assert_called_once()

    def test_camera_interrupt_stops_stream(self):
        reader = self.setup_camera()
        with self.assertRaises(KeyboardInterrupt), self.driver as d, d.camera():
            raise KeyboardInterrupt()
        self.assertEqual(self.backend.events[-2:], ["streamoff", "end"])
        reader.stop.assert_called_once()

    def test_camera_decoder_failure_stops_stream(self):
        self.setup_camera()
        self.backend.get_frame_read = Mock(side_effect=RuntimeError("decoder"))
        with self.assertRaisesRegex(RuntimeError, "decoder"), self.driver as d, d.camera():
            self.fail("decoder must fail before yielding")
        self.assertEqual(self.backend.events[-2:], ["streamoff", "end"])

    def test_status_never_takes_off(self):
        with self.driver as d:
            self.assertEqual(d.status()["battery_percent"], 75)
        self.assertEqual(self.backend.events, [("connect", True), "battery?", "end"])

    def test_connection_failure_cleans_up(self):
        self.backend.connect_error = TimeoutError()
        with self.assertRaises(TimeoutError), self.driver:
            self.fail("must not enter")
        self.assertEqual(self.backend.events[-1], "end")

    def test_low_battery_prevents_takeoff(self):
        self.backend.battery = 49
        with self.driver as d, self.assertRaises(RuntimeError), d.flight():
            self.fail("must not enter")
        self.assertNotIn("takeoff", self.backend.events)
        self.assertNotIn("land", self.backend.events)

    def test_takeoff_lost_ack_still_lands_without_repeating_takeoff(self):
        self.backend.takeoff_error = TimeoutError()
        with self.driver as d, self.assertRaises(TimeoutError), d.flight():
            self.fail("must not enter")
        self.assertEqual(self.backend.events.count("takeoff"), 1)
        self.assertEqual(self.backend.events[-3:], [(0, 0, 0, 0), "land", "end"])

    def test_ctrl_c_lands(self):
        with self.assertRaises(KeyboardInterrupt), self.driver as d, d.flight():
            raise KeyboardInterrupt()
        self.assertEqual(self.backend.events[-3:], [(0, 0, 0, 0), "land", "end"])

    def test_timed_rc_repeats_then_zeroes_then_lands(self):
        with self.driver as d, d.flight():
            d.pulse(RC(fb=10), 0.12)
        self.assertEqual(self.backend.events.count((0, 10, 0, 0)), 3)
        self.assertAlmostEqual(self.now, 0.12)
        self.assertEqual(self.backend.events[-4:], [(0, 0, 0, 0), (0, 0, 0, 0), "land", "end"])

    def test_rc_exception_still_zeroes_and_lands(self):
        def broken_sleep(seconds):
            raise OSError("RC loop failed")
        self.driver._sleep = broken_sleep
        with self.assertRaises(OSError), self.driver as d, d.flight():
            d.pulse(RC(lr=10), 1)
        self.assertEqual(self.backend.events[-4:], [(0, 0, 0, 0), (0, 0, 0, 0), "land", "end"])

    def test_failed_zero_does_not_prevent_landing(self):
        self.backend.zero_fails = True
        with self.assertLogs(level="ERROR"), self.driver as d, d.flight():
            pass
        self.assertIn("land", self.backend.events)

    def test_land_retry(self):
        self.backend.land_failures = 1
        with self.assertLogs(level="ERROR"), self.driver as d, d.flight():
            pass
        self.assertEqual(self.backend.events.count("land"), 2)

    def test_unconfirmed_landing_retains_transport_until_physical_confirmation(self):
        self.backend.land_failures = 100
        with self.assertLogs(level="ERROR"), self.assertRaisesRegex(RuntimeError, "NI potrjen"), self.driver as d, d.flight():
            pass
        self.assertTrue(self.driver.landing_pending)
        self.assertNotIn("end", self.backend.events)
        self.driver.confirm_landed()
        self.driver.close()
        self.assertEqual(self.backend.events[-1], "end")

    def test_pulse_requires_flight(self):
        with self.driver as d, self.assertRaises(RuntimeError):
            d.pulse(RC(), 1)
        self.assertNotIn("takeoff", self.backend.events)

    def test_recovery_landing_can_connect_without_telemetry_or_battery(self):
        driver = _SdkDriver(wait_for_state=False, backend_factory=lambda host: self.backend)
        with driver as d:
            d.land()
        self.assertEqual(self.backend.events[0], ("connect", False))
        self.assertNotIn("battery?", self.backend.events)
        self.assertNotIn("takeoff", self.backend.events)

    def test_channel_validation(self):
        for value in (True, 1.5, -101, 101):
            with self.subTest(value=value), self.assertRaises(ValueError):
                RC(lr=value)


def test_feedback_samples_at_dispatch_time_without_intermediate_zeros(clock):
    backend = FakeTello()
    driver = _SdkDriver(backend_factory=lambda host: backend, clock=clock.monotonic, sleep=clock.sleep)
    calls = []

    def sample():
        calls.append(clock.monotonic())
        clock.sleep(0.005)
        if len(calls) <= 3:
            return RC(fb=len(calls))

    with driver as drone, drone.flight():
        drone.rc_feedback(sample)
        assert calls == pytest.approx([0, .05, .1, .15])
        assert backend.events[3:] == [RC(fb=i).channels for i in (1, 2, 3, 0)]


@pytest.mark.parametrize("failure", ["slow", "limit", "interrupt", "expired", "send"])
def test_feedback_aborts_neutralizes_and_lands(clock, failure):
    backend = FakeTello()
    driver = _SdkDriver(backend_factory=lambda host: backend, clock=clock.monotonic, sleep=clock.sleep)
    statuses = []

    def sample():
        if failure == "slow":
            clock.sleep(.025)
        if failure == "interrupt":
            raise KeyboardInterrupt
        return RC(lr=21 if failure == "limit" else 10)

    def send(*channels):
        if any(channels):
            raise OSError("dispatch")
        backend.events.append(channels)

    if failure == "send":
        backend.send_rc_control = send
    expected = {"limit": ValueError, "interrupt": KeyboardInterrupt, "send": OSError}.get(failure, TimeoutError)
    with pytest.raises(expected), driver as drone, drone.flight():
        drone.rc_feedback(sample, on_dispatch=lambda command, status: statuses.append(status))
    assert backend.events[-4:] == [RC().channels, RC().channels, "land", "end"]
    assert backend.events[3:-4] == [RC(lr=10).channels] * (200 if failure == "expired" else 0)
    assert statuses == (["completed"] * 200 if failure == "expired" else [] if failure == "interrupt" else ["failed"])


def test_rc_sequence_replaces_commands_at_20_hz_and_neutralizes():
    backend = FakeTello()
    now = 0.0
    sent = []
    commands = [RC(lr=10), RC(fb=9), RC(yaw=-8)]
    planned = [command.channels for command in commands]

    def sleep(seconds):
        nonlocal now
        now += seconds
        commands.clear()

    backend.send_rc_control = lambda *channels: sent.append((now, channels))
    driver = _SdkDriver(backend_factory=lambda host: backend, clock=lambda: now, sleep=sleep)
    with driver as drone, drone.flight():
        drone.rc_sequence(commands)
        assert [time for time, _ in sent] == pytest.approx([0, 0.05, 0.1, 0.15])
        assert [channels for _, channels in sent] == planned + [RC().channels]


@pytest.mark.parametrize("commands", [[], [RC()] * 201, [RC(lr=10), RC(lr=21)]])
def test_rc_sequence_validates_all_commands_before_sending(commands):
    backend = FakeTello()
    driver = _SdkDriver(backend_factory=lambda host: backend)
    with driver as drone, drone.flight():
        with pytest.raises(ValueError):
            drone.rc_sequence(commands)
        assert backend.events == [("connect", True), "battery?", "takeoff"]


def test_rc_sequence_deadline_avoids_sending_stale_commands():
    backend = FakeTello()
    now = 0.0

    def oversleep(seconds):
        nonlocal now
        now += 0.2

    driver = _SdkDriver(backend_factory=lambda host: backend, clock=lambda: now, sleep=oversleep)
    with driver as drone, drone.flight():
        with pytest.raises(TimeoutError, match="1/2"):
            drone.rc_sequence([RC(lr=10), RC(fb=10)])
        assert backend.events[-2:] == [(10, 0, 0, 0), (0, 0, 0, 0)]


def test_rc_sequence_stays_on_schedule_despite_send_cost_and_wakeup_jitter():
    backend = FakeTello()
    now = 2.0
    sent_at = []

    def send(*channels):
        nonlocal now
        if any(channels):
            sent_at.append(now)
        now += 0.002

    def sleep(seconds):
        nonlocal now
        now += seconds + 0.001

    backend.send_rc_control = send
    driver = _SdkDriver(backend_factory=lambda host: backend, clock=lambda: now, sleep=sleep)
    with driver as drone, drone.flight():
        drone.rc_sequence([RC(lr=10)] * 200)

    assert sent_at == pytest.approx([2.0 + index * 0.05 for index in range(200)], abs=0.0011)


def test_rc_sequence_stops_on_missed_slot_before_whole_sequence_deadline():
    backend = FakeTello()
    now = 0.0

    def sleep(seconds):
        nonlocal now
        now += seconds + 0.03

    driver = _SdkDriver(backend_factory=lambda host: backend, clock=lambda: now, sleep=sleep)
    with driver as drone, drone.flight():
        with pytest.raises(TimeoutError, match="1/10"):
            drone.rc_sequence([RC(lr=10)] * 10)
        assert backend.events[-2:] == [(10, 0, 0, 0), (0, 0, 0, 0)]


def test_rc_sequence_and_landing_errors_preserve_primary_error():
    backend = FakeTello()
    backend.zero_fails = True
    backend.land_failures = 100

    def interrupted_sleep(seconds):
        raise KeyboardInterrupt("RC interrupted")

    driver = _SdkDriver(backend_factory=lambda host: backend, sleep=interrupted_sleep)
    with pytest.raises(KeyboardInterrupt, match="RC interrupted") as failure:
        with driver as drone, drone.flight():
            drone.rc_sequence([RC(fb=10)])
    assert (0, 0, 0, 0) in backend.events
    assert "land" in backend.events
    assert "end" not in backend.events
    assert driver.landing_pending
    assert failure.value.preserve_drone_wifi is True
    assert len(failure.value.__notes__) == 3
    driver.confirm_landed()
    driver.close()
    assert backend.events[-1] == "end"


def test_manually_landed_flight_does_not_send_another_land_on_exit():
    backend = FakeTello()
    driver = _SdkDriver(backend_factory=lambda host: backend)
    with driver as drone, drone.flight():
        drone.land()
    assert backend.events.count("land") == 1


def test_camera_preserves_body_error_when_both_cleanup_actions_fail():
    backend = FakeTello()
    backend.set_video_bitrate = Mock()
    backend.streamon = Mock()
    backend.streamoff = Mock(side_effect=OSError("streamoff failed"))
    reader = Mock()
    reader.stop.side_effect = OSError("reader stop failed")
    backend.get_frame_read = lambda: reader
    driver = _SdkDriver(backend_factory=lambda host: backend)

    with pytest.raises(ValueError, match="original") as failure:
        with driver as drone, drone.camera():
            raise ValueError("original")
    backend.streamoff.assert_called_once()
    reader.stop.assert_called_once()
    assert any("streamoff failed" in note for note in failure.value.__notes__)
    assert any("reader stop failed" in note for note in failure.value.__notes__)


if __name__ == "__main__":
    unittest.main()

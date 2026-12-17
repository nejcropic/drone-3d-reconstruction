import csv
import json
from threading import Event
from time import monotonic, sleep
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest

from drone_capture.capture.video_sync import VideoFrame
from drone_capture.hardware._sdk import _SdkDriver
from drone_capture.hardware.tello import TelloDriver
from drone_capture.models import RC
from drone_capture.trajectory import CaptureWaypoint
from examples.drone.simulate_trajectory_segment import pose
from scripts.reconstruction import reconstruct
from scripts.simulation import video_session
from scripts.simulation.connection_recovery import Action, Decision
from scripts.simulation.recovery_tracking import TrackingStep
from scripts.simulation.video_session import VideoSession
from test_tello import FakeTello

CALIBRATION = dict(synthetic=True, relative_delay_seconds=0.0, translation_body_m=[0, 0, 0],
                   quaternion_body_from_camera_xyzw=[0, 0, 0, 1])


@pytest.fixture
def sdk():
    backend = FakeTello()
    backend.set_video_bitrate = Mock()
    backend.streamon = lambda: backend.events.append("streamon")
    backend.streamoff = lambda: backend.events.append("streamoff")
    backend.emergency = lambda: backend.events.append("emergency")
    backend.get_frame_read = Mock(return_value=Mock(frame=None))
    driver = TelloDriver()
    driver._sdk = _SdkDriver(backend_factory=lambda host: backend)
    return driver, backend


def test_video_flight_feedback_and_landing_order(sdk):
    driver, backend = sdk
    with driver, driver.video_flight() as sampler:
        assert sampler.latest() is None
        with pytest.raises(RuntimeError):
            driver.take_photo()
        with pytest.raises(RuntimeError):
            with driver.camera():
                pytest.fail()
        driver.rc_feedback(iter([RC(1), None]).__next__)
    events = backend.events
    assert events.index("streamon") < events.index("takeoff") < events.index((1, 0, 0, 0))
    assert events.index("land") < events.index("streamoff") < events.index("end")
    backend.get_frame_read.return_value.stop.assert_called_once()
    assert not sampler._thread.is_alive()


@pytest.mark.parametrize("manual", [True, False])
def test_video_cleanup_deferred_during_operator_recovery(sdk, manual):
    driver, backend = sdk
    with driver:
        backend.land_failures = 2
        with pytest.raises(RuntimeError):
            with driver.video_flight():
                if manual:
                    driver.emergency_stop()
        assert driver.sdk_landing_pending
        assert ("emergency" in backend.events) == manual
        assert "streamoff" not in backend.events
        driver.confirm_sdk_landed()
        assert backend.events[-1] == "streamoff"


def test_video_failure_lands_before_stream_cleanup(sdk):
    driver, backend = sdk
    with driver, pytest.raises(OSError, match="disk"):
        with driver.video_flight():
            raise OSError("disk")
    assert backend.events.index("land") < backend.events.index("streamoff")


def test_blocked_reader_does_not_delay_manual_emergency(sdk):
    driver, backend = sdk
    blocked, release = Event(), Event()

    class Reader:
        @property
        def frame(self):
            blocked.set()
            assert release.wait(3)

        def stop(self):
            assert release.is_set()

    backend.get_frame_read.return_value = Reader()
    with driver:
        try:
            with pytest.raises(RuntimeError):
                with driver.video_flight():
                    assert blocked.wait(2)
                    driver.emergency_stop()
            assert backend.events[-1] == "emergency"
        finally:
            release.set()
            driver.confirm_sdk_landed()
    assert backend.events[-2:] == ["streamoff", "end"]


def submit(record, tick, *, reason="healthy", pixels=None, x=0, age=0.01):
    now = tick / 20
    record.clock = lambda: now
    sample = pose(tick, (x, 1, 0), 0).measurement
    frame = VideoFrame(tick, now - age, pixels)
    step = TrackingStep(Decision(Action.HOLD if reason == "hold" else Action.RUN, reason), None, RC(), 0)
    record.submit([sample], step, SimpleNamespace(latest=lambda **kwargs: frame), now)


POINT = CaptureWaypoint(0, 1, 0, 1, 0, True)
PIXELS = np.random.default_rng(42).integers(0, 255, (40, 60, 3), dtype=np.uint8)


def test_session_filters_and_reconstructs(tmp_path):
    folder = tmp_path / "session"
    with VideoSession(folder, [(0, POINT)], CALIBRATION) as record:
        for tick, options in enumerate([
            {}, dict(reason="hold"), dict(reason="recovered"), {}, dict(age=0.2),
            dict(pixels=np.zeros_like(PIXELS)), dict(x=0.05, pixels=PIXELS),
            dict(pixels=PIXELS, age=0.04), dict(pixels=PIXELS), dict(pixels=PIXELS)
        ], 1):
            submit(record, tick, **options)
            deadline = monotonic() + 2
            while record.rejected + len(record.saved) < tick:
                assert monotonic() < deadline and not record.error
                sleep(0.001)
    assert record.saved == {1}
    with (folder / "capture_metadata.csv").open() as stream:
        row, = csv.DictReader(stream)
    assert row["sequence"] == "9"
    assert (folder / row["filename"]).is_file()
    work = tmp_path / "work"
    reconstruct.main([str(work), "sync", "--session", str(folder)])
    assert json.loads((work / "quality.json").read_text())["sync"] == {"frames": 1, "matched": 1}
    with (work / "sync/camera.csv").open() as stream:
        camera, = csv.DictReader(stream)
    assert camera["filename"] == "view_0001.png"
    assert camera["pose_frame"] == "camera"


def test_blocked_encoder_never_blocks_producer(tmp_path, monkeypatch):
    blocked, release = Event(), Event()

    def encode(*args):
        blocked.set()
        assert release.wait(3)
        raise OSError("encoder failed")

    monkeypatch.setattr(video_session.cv2, "imencode", encode)
    record = VideoSession(tmp_path / "session", [(0, POINT)], CALIBRATION)
    with pytest.raises(RuntimeError, match="writer failed"):
        with record:
            try:
                submit(record, 1)
                submit(record, 2, pixels=PIXELS)
                assert blocked.wait(2)
                for tick in range(3, 7):
                    submit(record, tick)
                with pytest.raises(RuntimeError, match="queue full"):
                    submit(record, 7)
            finally:
                release.set()
    assert not record.worker.is_alive()
    assert not record.saved

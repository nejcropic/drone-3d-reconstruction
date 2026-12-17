"""Check the video-flight supervisor forwarding without opening a connection."""

from contextlib import contextmanager, nullcontext
from types import SimpleNamespace

import pytest

from drone_capture.capture import video_sync
from drone_capture.hardware.tello import TelloDriver


@pytest.mark.parametrize("fail", [False, True])
def test_video_takeoff_callback_keeps_camera_context_and_propagates_abort(monkeypatch, fail):
    events = []

    class Sampler:
        def __init__(self, reader, *, on_frame):
            events.append("sampler")

        def start(self):
            return self

        def stop(self):
            events.append("stop")

        def wait(self):
            events.append("wait")

    @contextmanager
    def camera():
        events.append("camera")
        try:
            yield object()
        finally:
            events.append("camera_closed")

    @contextmanager
    def flight(*, before_takeoff, during_takeoff, require_landing_confirmation):
        assert require_landing_confirmation
        before_takeoff()
        try:
            during_takeoff()
            events.append("takeoff_ack")
            yield
        finally:
            events.append("land_cleanup")

    adapter = SimpleNamespace(camera=camera, flight=flight, landing_pending=False)
    driver = TelloDriver.__new__(TelloDriver)
    driver._sdk = adapter
    driver._active_operation = None
    driver._pending_video = None
    monkeypatch.setattr(driver, "_operation", lambda *_: nullcontext(adapter))
    monkeypatch.setattr(TelloDriver, "sdk_landing_pending", property(lambda _: False))
    monkeypatch.setattr(video_sync, "VideoFrameSampler", Sampler)

    def during():
        events.append("supervise")
        if fail:
            raise RuntimeError("abort")

    def run():
        with driver.video_flight(before_takeoff=lambda: events.append("authorize"),
                                 prepare_video=lambda _: events.append("prepare"),
                                 during_takeoff=during, require_landing_confirmation=True):
            events.append("control")

    if fail:
        with pytest.raises(RuntimeError, match="abort"):
            run()
    else:
        run()
    assert events == ["camera", "sampler", "prepare", "authorize", "supervise",
                      *([] if fail else ["takeoff_ack", "control"]), "land_cleanup", "stop", "wait", "camera_closed"]

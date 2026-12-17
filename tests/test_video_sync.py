from dataclasses import replace
import math
from threading import Event
from time import monotonic, sleep

import numpy as np
import pytest

from drone_capture.capture.video_sync import PoseTimeline, SpatialPose, VideoFrameSampler, camera_pose
from drone_capture.models import OptiTrackMeasurement


def measurement(i, t, *, valid=True, q=(0, 0, 0, 1)):
    return OptiTrackMeasurement(15, i, 2*t, 0., 0., *q, valid, valid, t, t, 0)


def test_delay_and_slerp():
    a = measurement(1, 0.)
    b = measurement(2, 0.04, q=(0, 1, 0, 0))
    match = PoseTimeline([a, b]).match(0.12, relative_delay_seconds=0.10)
    assert match.target_time == pytest.approx(0.02)
    assert match.pose.position_m == pytest.approx((0.04, 0, 0))
    assert match.pose.quaternion_xyzw == pytest.approx((0, math.sqrt(0.5), 0, math.sqrt(0.5)))
    assert (match.before_frame, match.after_frame) == (1, 2)


@pytest.mark.parametrize("change", [{"tracking_valid": False}, {"reported_tracking_valid": False},
    {"session_generation": 1}, {"rigid_body_id": 2}, {"frame_number": 1}, {"qw": 0}])
def test_refuses_bad_bracket(change):
    a, b = measurement(1, 0.), measurement(2, 0.04)
    assert PoseTimeline([a, replace(b, **change)]).match(0.02, relative_delay_seconds=0) is None


def test_gap_invalid_exact_and_extrapolation():
    poses = PoseTimeline([measurement(1, 0.), measurement(2, 0.1, valid=False), measurement(3, 0.2)])
    for t in (-0.01, 0.05, 0.1, 0.15, 0.21):
        assert poses.match(t, relative_delay_seconds=0) is None
    assert poses.match(0.2, relative_delay_seconds=0).pose.position_m == pytest.approx((0.4, 0, 0))
    assert PoseTimeline([measurement(1, 0.), measurement(2, 0.1)]).match(0.05, relative_delay_seconds=0) is None


def test_quaternion_sign_and_extrinsics():
    q = (0, math.sqrt(0.5), 0, math.sqrt(0.5))
    a, b = measurement(1, 0., q=q), measurement(2, 0.02, q=tuple(-x for x in q))
    match = PoseTimeline([a, b]).match(0.01, relative_delay_seconds=0)
    assert match.pose.quaternion_xyzw == pytest.approx(q)
    p = camera_pose(SpatialPose((1, 2, 3), q), translation_body_m=(0.1, 0, 0),
                    quaternion_body_from_camera_xyzw=(0, 0, 0, 1))
    assert p.position_m == pytest.approx((1, 2, 2.9))
    assert p.quaternion_xyzw == pytest.approx(q)


def test_invalid_timestamps():
    with pytest.raises(ValueError):
        PoseTimeline([measurement(1, 0.), measurement(2, 0.)])
    with pytest.raises(ValueError):
        PoseTimeline([measurement(1, 0.)]).match(0, relative_delay_seconds=float('nan'))


class Reader:
    def __init__(self):
        self.image = np.zeros((8, 8, 3), dtype=np.uint8)
        self.read = Event()
        self.failure = False

    @property
    def frame(self):
        if self.failure:
            raise OSError("decoder")
        image = self.image
        self.read.set()
        return image


def wait_for(predicate):
    deadline = monotonic() + 2
    while monotonic() < deadline:
        value = predicate()
        if value is not None:
            return value
        sleep(0.001)
    pytest.fail("Worker did not respond.")


def test_video_sampler_freshness_identity_and_copy():
    reader = Reader()
    with VideoFrameSampler(reader, poll_seconds=0.001) as sampler:
        assert reader.read.wait(1)
        assert sampler.latest() is None
        reader.image = np.ones((8, 8, 3), dtype=np.uint8)
        frame = wait_for(sampler.latest)
        assert frame.sequence == 1
        reader.image[:] = 2
        assert np.all(frame.pixels == 1) and not frame.pixels.flags.writeable
        assert sampler.latest(after_sequence=1) is None
        sleep(0.02)
        assert sampler.latest(max_age_seconds=0.01) is None
        reader.image = np.full((8, 8, 3), 3, dtype=np.uint8)
        assert wait_for(lambda: sampler.latest(after_sequence=1)).sequence == 2


def test_video_sampler_worker_error_propagates():
    reader = Reader()
    sampler = VideoFrameSampler(reader, poll_seconds=0.001).start()
    try:
        assert reader.read.wait(1)
        reader.failure = True
        with pytest.raises(RuntimeError, match="Video sampler failed"):
            wait_for(sampler.latest)
    finally:
        sampler.stop()
        with pytest.raises(RuntimeError, match="Video sampler failed"):
            sampler.wait(1)


def test_source_clock_handles_quantized_receive_times():
    a = measurement(1, 0.)
    b = replace(measurement(2, 0.02), received_monotonic_seconds=0.)
    timeline = PoseTimeline([a, b], source_to_host_offset_seconds=10.)
    assert timeline.match(10.01, relative_delay_seconds=0).pose.position_m == pytest.approx((0.02, 0, 0))
    with pytest.raises(ValueError):
        PoseTimeline([a, replace(b, session_generation=1)], source_to_host_offset_seconds=10.)


def test_csv_alignment(tmp_path):
    import csv
    from scripts.reconstruction.synchronize_video import synchronize

    poses = tmp_path / "poses.csv"
    fields = ("rigid_body_id", "frame_number", "session_generation", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw",
              "tracking_valid", "reported_tracking_valid", "source_timestamp_seconds", "received_monotonic_seconds")
    with poses.open("w", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        for i, t in enumerate((0., 0.02, 0.04)):
            m = measurement(i, t, valid=i != 2)
            row = {k: getattr(m, k) for k in fields}
            row.update(tracking_valid=int(m.tracking_valid), reported_tracking_valid=int(m.reported_tracking_valid))
            writer.writerow(row)
    frames = tmp_path / "frames.csv"
    frames.write_text("filename,observed_monotonic_seconds\na.png,0.11\nb.png,0.13\n")
    output = tmp_path / "matched.csv"
    assert synchronize(poses, frames, output, relative_delay_seconds=0.1) == (2, 1, None)
    with output.open() as stream:
        a, b = csv.DictReader(stream)
    assert a["pose_matched"] == "True" and a["pose_frame"] == "rigid_body"
    assert float(a["x_m"]) == pytest.approx(0.02)
    assert b["pose_matched"] == "False" and b["x_m"] == ""


def test_noncommuting_camera_and_body_rotations():
    s = math.sqrt(.5)
    result = camera_pose(SpatialPose((1, 2, 3), (0, s, 0, s)),
                         translation_body_m=(1, 2, 3),
                         quaternion_body_from_camera_xyzw=(s, 0, 0, s))
    assert result.position_m == pytest.approx((4, 4, 2))
    assert result.quaternion_xyzw == pytest.approx((.5, .5, -.5, .5))


def test_roundoff_at_exact_sample_next_to_invalid_pose():
    timeline = PoseTimeline([measurement(1, .05), measurement(2, .06, valid=False)])
    assert timeline.match(.15, relative_delay_seconds=.1).before_frame == 1
    assert timeline.match(.15 - 1e-8, relative_delay_seconds=.1) is None


@pytest.mark.parametrize("receive", [-1., math.nan])
def test_source_clock_does_not_hide_invalid_receiver_clock(receive):
    with pytest.raises(ValueError):
        PoseTimeline([measurement(1, 0.), replace(measurement(2, .02), received_monotonic_seconds=receive)],
                     source_to_host_offset_seconds=0.)

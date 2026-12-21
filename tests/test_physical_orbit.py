import csv
import itertools
import json
import math
import sys
from contextlib import nullcontext
from queue import Empty, Queue
from threading import Event
from time import sleep
from types import SimpleNamespace
from unittest.mock import Mock

import numpy as np
import pytest
import yaml
from test_tello import FakeTello

from drone_capture.capture import video_sync
from drone_capture.capture.video_sync import VideoFrame
from drone_capture.hardware._sdk import _SdkDriver
from drone_capture.hardware.optitrack import OptiTrackTimeout
from drone_capture.hardware.tello import TelloDriver
from drone_capture.models import RC, OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
from examples.drone._optitrack_mapping import mapping_location, save_mapping
from scripts.reconstruction import analyze_physical_orbit as analysis
from drone_capture.flight import orbit_recording
from scripts.flight import physical_orbit as orbit

RC_LIMIT = yaml.safe_load((orbit.ROOT / "config.yaml").read_text(encoding="utf-8"))["physical_orbit"]["controller"]["rc_limit"]


@pytest.fixture
def config(tmp_path):
    settings = yaml.safe_load((orbit.ROOT / "config.yaml").read_text(encoding="utf-8"))
    settings["physical_orbit"].update(
        center_xz_m=[0, 0], x_bounds_m=[-1.25, 1.25], z_bounds_m=[-1.25, 1.25],
        speed_m_s=0.03, max_flight_seconds=160, nose_axis="+X",
    )
    path = tmp_path / "config.yaml"
    path.write_text(yaml.safe_dump(settings))
    folder, identity = mapping_location(path)
    folder.mkdir(parents=True)
    save_mapping(folder / "mapping.json", identity, ((0, 0.005), (0.005, 0)))
    return path


def test_plan_and_hardware_gates(config, monkeypatch, tmp_path):
    monkeypatch.setattr(orbit, "drone_wifi", lambda *_: pytest.fail("unexpected hardware"))
    orbit.main([])
    with pytest.raises(SystemExit):
        orbit.main(["fly", str(tmp_path / "out")])
    path = tmp_path / "no_mapping/config.yaml"
    path.parent.mkdir()
    path.write_bytes((orbit.ROOT / "config.yaml").read_bytes())
    assert "unverified" in orbit.plan(path, physical=True)["response_source"]
    settings = yaml.safe_load(config.read_text())
    for key, value in (
        ("x_bounds_m", [-1, 0.5]),
        ("height_y_m", 2),
        ("clearance_m", 0.5),
        ("max_flight_seconds", 10),
        ("battery_percent_per_minute", 301),
        ("speed_m_s", 0.3),
        ("yaw_rate_deg_s", float("nan")),
        ("controller", None),
        ("controller", {"kp": 1.5, "kd": 1.0}),
        ("controller", {"kp": 0, "kd": 1.0, "rc_limit": 20}),
        ("controller", {"kp": 1.5, "kd": -1, "rc_limit": 20}),
        ("controller", {"kp": 1.5, "kd": 1.0, "rc_limit": 20.0}),
        ("controller", {"kp": 1.5, "kd": 1.0, "rc_limit": 101}),
    ):
        config.write_text(yaml.safe_dump(settings | {"physical_orbit": settings["physical_orbit"] | {key: value}}))
        with pytest.raises((ValueError, RuntimeError)):
            orbit.plan(config, physical=True)
    settings["optitrack"]["rigid_body_id"] += 1
    config.write_text(yaml.safe_dump(settings))
    with pytest.raises(ValueError, match="Preslikava"):
        orbit.plan(config, physical=True)


class Tracker:
    def __init__(self, clock, backend):
        self.clock = clock
        self.backend = backend
        self.samples = Queue()
        self.frame = 0
        self.failure = None
        self.y_offset = 0
        self.marker_yaw_offset = 0
        self.x_offset = self.z_offset = 0
        self.start = None
        _ = self.latest_status

    @property
    def latest_status(self):
        now = self.clock.seconds
        self.frame += 1
        airborne = "takeoff" in self.backend.events
        if airborne and self.start is None:
            self.start = now
        elapsed = now - self.start if airborne else 0
        # Climb during the 2 s takeoff wait, hold while the controller settles, then circle
        # with the reference (0.6 m at 30 mm/s) at persistent 90 mm / 7 degree errors.
        angle = max(0, elapsed - 8) * math.tau / 126
        radius = 0.66 + 0.03 * min(elapsed, 1)
        valid = not (19.99 <= elapsed < 20.04 or (elapsed >= 9 and self.failure == "loss"))
        if elapsed >= 9 and self.failure == "clearance":
            radius = 0.2
        if elapsed >= 9 and self.failure == "volume":
            radius = 2
        yaw = (math.pi - angle + self.marker_yaw_offset + (0.12 if elapsed >= 1 else 0)) / 2
        measurement = OptiTrackMeasurement(
            15,
            self.frame,
            self.x_offset + radius * math.cos(angle),
            self.y_offset + 0.05 + 0.8 * min(elapsed, 1),
            self.z_offset + radius * math.sin(angle),
            0,
            math.sin(yaw),
            0,
            math.cos(yaw),
            valid,
            valid,
            now,
            now,
            0,
        )
        state = OptiTrackSampleState.VALID if valid else OptiTrackSampleState.TRACKING_INVALID
        snapshot = OptiTrackSnapshot(state, measurement, 0, self.frame)
        self.samples.put(snapshot)
        return snapshot

    def wait_for_new_measurement(self, timeout):
        try:
            return self.samples.get(timeout=timeout)
        except Empty:
            raise OptiTrackTimeout("empty", OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 0))


@pytest.fixture
def rig(tmp_path, clock, monkeypatch, config):
    backend = FakeTello()
    backend.battery = 95

    def takeoff(on_wait=None):
        # The SDK reply arrives 2 s later; supervision runs every 10 ms meanwhile.
        backend.events.append("takeoff")
        for _ in range(200):
            clock.sleep(0.01)
            if on_wait is not None:
                on_wait()

    backend.takeoff = takeoff
    backend.set_video_bitrate = Mock()
    backend.streamon = lambda: backend.events.append("streamon")
    backend.streamoff = lambda: backend.events.append("streamoff")
    backend.emergency = lambda: backend.events.append("emergency")
    tracker = Tracker(clock, backend)
    rng = np.random.default_rng(42)

    class Reader:
        @property
        def frame(self):
            return rng.integers(0, 255, (20, 20, 3), dtype=np.uint8)

        def stop(self):
            pass

    backend.get_frame_read = Reader

    def advance(dt):
        clock.sleep(dt)
        if tracker.start is None or tracker.frame % 100 == 0:
            sleep(0.01)

    driver = TelloDriver()
    driver._sdk = _SdkDriver(rc_limit=RC_LIMIT, backend_factory=lambda host: backend, clock=clock.monotonic, sleep=advance)
    answers = ["VZLET", "PRISTAL"]

    def reply(prompt):
        assert "streamon" in backend.events and "end" not in backend.events and "streamoff" not in backend.events
        if not answers:
            pytest.fail("unexpected confirmation")
        command = answers.pop(0)
        backend.events.append(command)
        return command

    monkeypatch.setattr(
        orbit,
        "sys",
        SimpleNamespace(platform="win32", stdin=SimpleNamespace(isatty=lambda: True), exception=sys.exception),
    )
    monkeypatch.setattr(orbit, "drone_wifi", lambda _: nullcontext())
    monkeypatch.setattr(orbit, "OptiTrackDriver", lambda **kwargs: nullcontext(tracker))
    monkeypatch.setattr(orbit, "TelloDriver", lambda **kwargs: driver)
    monkeypatch.setattr(orbit, "monotonic", clock.monotonic)
    monkeypatch.setattr(video_sync, "monotonic", clock.monotonic)
    monkeypatch.setattr(orbit, "sleep", advance)
    monkeypatch.setattr(orbit, "_operator_key", lambda: None)
    monkeypatch.setattr("builtins.input", reply)
    monkeypatch.setattr(analysis.offline_colmap, "sparse", Mock(return_value={"registered": 3}))
    folder = tmp_path / "run"
    return SimpleNamespace(
        backend=backend,
        driver=driver,
        tracker=tracker,
        answers=answers,
        folder=folder,
        acquire=lambda fly=True: orbit.acquire(folder, config=config, fly=fly),
    )


def test_budget_without_one_orbit_prevents_takeoff(rig, tmp_path):
    rig.tracker.y_offset = 1.2
    config = tmp_path / "example/config.yaml"
    config.parent.mkdir()
    config.write_bytes((orbit.ROOT / "config.yaml").read_bytes())
    rig.tracker.x_offset, rig.tracker.z_offset = orbit.settings(config)["center_xz_m"]
    rig.tracker.marker_yaw_offset = -math.pi / 2
    rig.backend.battery = 60
    result = orbit.acquire(rig.folder, config=config, fly=True)
    assert result["launch_origin_y_m"] == pytest.approx(1.25)
    assert result["heading_error_deg"] == pytest.approx(0)
    assert result["flight_settings"]["height_y_m"] == pytest.approx(2.1)
    assert result["flight_settings"]["y_bounds_m"] == pytest.approx([1.6, 2.75])
    assert "unverified" in result["response_source"]
    assert result["horizontal_response"] == orbit.MEASURED_RESPONSE
    assert result["flight_budget_s"] == 75
    assert "Too little time" in result["termination"]
    assert "takeoff" not in rig.backend.events and not result["landing_confirmed"]
    assert not result["reference_completed"]


def test_negative_z_nose_rotates_local_calibration_and_feedback(config, rig):
    settings = yaml.safe_load(config.read_text())
    settings["physical_orbit"]["nose_axis"] = "-Z"
    config.write_text(yaml.safe_dump(settings))
    folder, identity = mapping_location(config)
    save_mapping(folder / "mapping.json", identity, ((0.005, 0), (0, -0.005)))
    rig.tracker.marker_yaw_offset = -math.pi / 2
    result = rig.acquire()
    assert result["horizontal_response"] == ((0, 0.005), (0.005, 0))
    assert result["reference_completed"] and result["landing_confirmed"]
    assert result["yaw_rmse_deg"] < 10
    assert result["heading_error_deg"] == pytest.approx(0)


def test_absolute_height_keeps_ceiling_and_accepts_elevated_pad(config):
    options = orbit.settings(config)
    options.pop("height_reference")
    pose = SimpleNamespace(position=(0.6, 0.45, 0), yaw=180)
    result = {"battery_before": 95, "min_battery": 50, "orbit_seconds": 130}
    orbit._launch(options, pose, result)
    assert result["flight_settings"]["height_y_m"] == 0.85
    with pytest.raises(RuntimeError, match="outside_flight_volume"):
        orbit.check_volume(result["flight_settings"], (0.6, 1.51, 0))
    with pytest.raises(RuntimeError, match="Launch Y"):
        orbit._launch(options, SimpleNamespace(position=(0.6, 0.9, 0), yaw=180), result)


def test_ground_check_without_orbit_settings(rig, config):
    options = yaml.safe_load(config.read_text())
    del options["physical_orbit"]
    config.write_text(yaml.safe_dump(options))
    rig.backend.battery = 55
    result = rig.acquire(fly=False)
    assert result["termination"] == "ground_check"
    assert "takeoff" not in rig.backend.events


@pytest.mark.parametrize("fly", [False, True])
def test_launch_volume_reports_both_axes_before_prompt(rig, fly):
    rig.tracker.x_offset = 1
    rig.tracker.z_offset = -1.25
    result = rig.acquire(fly=fly)
    message = result["termination" if fly else "geometry_warning"]
    assert "outside_flight_volume (launch)" in message
    assert "X=1.6600" in message and "x_bounds_m" in message
    assert "Z=-1.2500" in message and "z_bounds_m" in message
    assert result["launch_xyz_m"] == pytest.approx((1.66, 0.05, -1.25))
    assert rig.answers == ["VZLET", "PRISTAL"]
    assert "takeoff" not in rig.backend.events
    if not fly:
        assert result["termination"] == "ground_check"


def test_supervised_circle_with_tracking_errors_and_short_hold(rig):
    result = rig.acquire()
    assert "error" not in result and "analysis_error" not in result, result
    assert result["reference_completed"] and result["landing_confirmed"]
    assert result["position_rmse_m"] > 0.075 and result["yaw_rmse_deg"] > 3
    assert result["measured_sweep_deg"] > 350
    assert result["recording_available"] and result["raw_poses"] > 200
    assert not result["synthetic"] and not result["camera_calibrated"]
    events = rig.backend.events
    assert events.index("streamon") < events.index("VZLET") < events.index("takeoff")
    assert events.index("land") < events.index("PRISTAL") < events.index("streamoff") < events.index("end")
    assert events.count("takeoff") == 1 and "emergency" not in events
    with (rig.folder / "rc.csv").open() as stream:
        calls = list(csv.DictReader(stream))
    assert len(calls) > 200 and all(row["status"] == "completed" for row in calls)
    assert all(max(map(abs, event)) <= result["rc_limit"] for event in events if type(event) is tuple and len(event) == 4)
    log = (rig.folder / "events.csv").read_text()
    assert "tracking_hold" in log and "tracking_recovered" in log
    with (rig.folder / "sdk_state.csv").open() as stream:
        assert len(list(csv.DictReader(stream))) > 1  # onboard state beside OptiTrack
    with (rig.folder / "flight.csv").open() as stream:
        rows = list(csv.DictReader(stream))
    assert all(
        a["trajectory_time_s"] == b["trajectory_time_s"] for a, b in itertools.pairwise(rows) if b["action"] == "hold"
    )


@pytest.mark.parametrize(
    ("failure", "reason"),
    [
        ("loss", "0,20"),
        ("clearance", "object_clearance"),
        ("volume", "outside_flight_volume"),
        ("abort", "operator_abort"),
        ("battery", "low_battery"),
        ("sdk", "stale_sdk"),
        ("emergency", "manual_emergency"),
    ],
)
def test_control_stop_preserves_partial_recording(rig, failure, reason, monkeypatch):
    rig.tracker.failure = failure

    def key():
        if rig.tracker.frame > 30:
            if failure == "battery":
                rig.backend.battery = 10
            if failure == "sdk":
                rig.backend.get_current_state = dict
            if failure in ("abort", "emergency"):
                return failure

    monkeypatch.setattr(orbit, "_operator_key", key)
    result = rig.acquire()
    assert reason in result["termination"], result
    assert result["landing_confirmed"] and not result["reference_completed"]
    assert ("emergency" in rig.backend.events) == (failure == "emergency")
    assert ("land" in rig.backend.events) == (failure != "emergency")
    assert (rig.folder / "analysis/summary.json").exists() and result["recording_available"]


def test_lost_land_replies_retain_stream_and_wifi_until_confirmation(rig, monkeypatch):
    rig.answers.insert(1, "LAND")
    rig.backend.land_failures = 2
    monkeypatch.setattr(orbit, "_operator_key", lambda: "abort")
    result = rig.acquire()
    assert result["landing_confirmed"] and result["termination"] == "operator_abort"
    assert result["cleanup_errors"] and rig.backend.events.count("land") == 3
    assert rig.backend.events.index("PRISTAL") < rig.backend.events.index("end")


@pytest.mark.parametrize("reason", ["decline", "battery", "ground"])
def test_no_takeoff(rig, reason):
    if reason == "decline":
        rig.answers[:] = ["no"]
    elif reason == "battery":
        rig.backend.battery = 51
    result = rig.acquire(fly=reason != "ground")
    assert ("error" in result) == (reason != "ground")
    assert "takeoff" not in rig.backend.events and "land" not in rig.backend.events
    assert rig.backend.events[-1] == "end"


def test_deadline_still_bounds_long_feedback(clock):
    backend = FakeTello()
    sdk = _SdkDriver(backend_factory=lambda _: backend, clock=clock.monotonic, sleep=clock.sleep)
    with sdk, pytest.raises(TimeoutError), sdk.flight():
        sdk.rc_feedback(lambda: RC(1), flight_deadline=11)
    assert backend.events.count((1, 0, 0, 0)) == 220
    assert "land" in backend.events


def test_video_overload_and_failed_write_keep_frames(tmp_path, monkeypatch, rig):
    started, release = Event(), Event()
    encode = orbit_recording.cv2.imencode
    calls = 0

    def slow(*args):
        nonlocal calls
        calls += 1
        if calls == 1:
            started.set()
            assert release.wait(3)
        if calls == 2:
            raise OSError("disk")
        return encode(*args)

    monkeypatch.setattr(orbit_recording.cv2, "imencode", slow)
    with orbit_recording.OrbitRecording(tmp_path, rig.tracker) as recorder:
        pixels = np.zeros((10, 10, 3), np.uint8)
        recorder.observe(VideoFrame(1, 0, pixels))
        assert started.wait(2)
        for i in range(2, 20):
            recorder.observe(VideoFrame(i, i, pixels))
        recorder.event("still_alive")
        release.set()
    assert recorder.queue_drops == 6 and recorder.write_failures == 1
    assert recorder.saved == 12 and recorder.summary()["dropped_frames"] == 7
    assert "still_alive" in (tmp_path / "events.csv").read_text()
    assert (tmp_path / "frames/00000001.jpg").exists()


def test_incomplete_orbit_reconstructs_with_and_without_matches(tmp_path, monkeypatch):
    folder = tmp_path / "partial"
    frames = folder / "frames"
    frames.mkdir(parents=True)
    (folder / "result.json").write_text(
        json.dumps(
            {
                "synthetic": True,
                "termination": "operator_abort",
                "reference_completed": False,
                "landing_confirmed": True,
                "settings": {"center_xz_m": [0, 0]},
            }
        )
    )
    rng = np.random.default_rng(42)
    with (folder / "frames.csv").open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["sequence", "filename", "observed_monotonic_seconds"])
        for i in range(6):
            name = f"{i}.jpg"
            image = rng.integers(0, 255, (40, 40, 3), dtype=np.uint8)
            if i == 4:
                image[:] = 0
            (frames / name).write_bytes(orbit_recording.cv2.imencode(".jpg", image)[1].tobytes())
            writer.writerow([i, name, i * 0.1])
    (frames / "6.jpg").write_bytes((frames / "1.jpg").read_bytes())
    (frames / "7.jpg").write_bytes(b"damaged")
    (folder / "poses.csv").write_text(
        "rigid_body_id,frame_number,x_m,y_m,z_m,qx,qy,qz,qw,tracking_valid,reported_tracking_valid,"
        "source_timestamp_seconds,received_monotonic_seconds,session_generation\n"
        "15,1,1,1,0,0,0,0,1,1,1,0,0,0\n"
        "15,2,1,1,0,0,0,0,1,1,1,0.01,0,0\n"
        "15,3,1,1,0,0,0,0,1,1,1,0.1,0.1,0\n"
        "15,4,0,1,1,0,0,0,1,1,1,0.2,0.2,0\n"
    )
    sparse = Mock(side_effect=ValueError("No model"))
    monkeypatch.setattr(analysis.offline_colmap, "sparse", sparse)
    output = tmp_path / "report"
    result = analysis.analyze(folder, output)
    sparse.assert_called_once()
    assert result["reconstruction"]["status"] == "failed"
    assert result["synthetic"] and not result["reference_completed"] and result["landing_confirmed"]
    assert result["usable_images"] == 4 and result["selected_without_pose"] == 2
    assert result["angular_coverage_deg"] == 90
    assert result["unreadable_frames"] == result["exact_duplicates"] == 1
    assert len(list((output / "images").glob("*.jpg"))) == 4
    with pytest.raises(FileExistsError):
        analysis.analyze(folder, output)


def test_failed_dispatch(rig):
    def fail(*channels):
        if any(channels):
            raise OSError("RC transport lost")

    rig.backend.send_rc_control = fail
    result = rig.acquire()
    assert "RC transport lost" in result["termination"] and result["landing_confirmed"]
    assert "failed" in (rig.folder / "rc.csv").read_text()
    assert "land" in rig.backend.events


def test_lost_takeoff_ack_never_retries_takeoff(rig):
    def fail(on_wait=None):
        rig.backend.events.append("takeoff")
        raise TimeoutError("no takeoff reply")

    rig.backend.takeoff = fail
    result = rig.acquire()
    assert "no takeoff reply" in result["termination"] and result["landing_confirmed"]
    assert rig.backend.events.count("takeoff") == rig.backend.events.count("land") == 1
    assert rig.backend.events.index("PRISTAL") < rig.backend.events.index("end")


def test_projected_touchdown_uses_orbit_volume_and_object_clearance(config):
    o = orbit.settings(config)  # center (0, 0), bounds +/-1.25, exclusion 0.37 m
    orbit.check_touchdown(o, (0.8, 0.85, 0.0), (0.0, 0.0, 0.0), 0.05)
    orbit.check_touchdown(o, (0.8, 0.05, 0.0), (0.2, 0.0, 0.0), 0.05)  # on the pad: no travel
    with pytest.raises(RuntimeError, match="projected_touchdown"):
        orbit.check_touchdown(o, (0.8, 0.85, 0.0), (0.15, 0.0, 0.0), 0.05)  # beyond X = 1.25
    with pytest.raises(RuntimeError, match="projected_touchdown"):
        orbit.check_touchdown(o, (0.8, 0.85, 0.0), (-0.2, 0.0, 0.0), 0.05)  # into the object clearance
    with pytest.raises(RuntimeError, match="projected_touchdown"):
        orbit.check_touchdown(o, (0.8, 0.85, 0.0), (math.nan, 0.0, 0.0), 0.05)


def test_ground_recording_sends_no_flight_commands(rig, config, monkeypatch):
    advance = orbit.sleep
    # Nothing polls the tracker while recording; its stream continues.
    monkeypatch.setattr(orbit, "sleep", lambda dt: (advance(dt), rig.tracker.latest_status))
    result = orbit.acquire(rig.folder, config=config, fly=False, record_seconds=5)
    assert result["termination"] == "recording_finished" and result["mode"] == "record", result
    assert "takeoff" not in rig.backend.events and "land" not in rig.backend.events
    assert not any(type(event) is tuple and len(event) == 4 for event in rig.backend.events)
    assert result["saved_frames"] and result["raw_poses"]


@pytest.mark.parametrize("arguments", [
    ["record", "--physical", "--seconds", "600"], ["preflight", "--physical", "--strategy", "improved"],
    ["record", "--physical", "--heights", "0.6"], ["record"]])
def test_invalid_mode_options_never_reach_hardware(arguments, monkeypatch):
    monkeypatch.setattr(orbit, "acquire", lambda *_, **__: pytest.fail("unexpected hardware"))
    with pytest.raises(SystemExit):
        orbit.main(arguments)


def test_improved_flight_logs_its_speed(rig, config):
    result = orbit.acquire(rig.folder, config=config, fly=True, strategy="improved")
    assert result["strategy"] == "improved", result
    with (rig.folder / "flight.csv").open() as stream:
        scales = [float(row["speed_scale"]) for row in csv.DictReader(stream)]
    # The fake aircraft keeps a 90 mm and 7 degree error.
    assert min(scales) < 0.95 and max(scales) == 1

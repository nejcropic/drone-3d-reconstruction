from contextlib import contextmanager, nullcontext
import json
from types import SimpleNamespace

import pytest

from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot, RC
from examples.drone import optitrack_calibration as calibration, optitrack_step


@pytest.mark.parametrize("failure", [None, "stale", "drift", "session", "recording", "send", "interrupt", "late"])
def test_trial_core(monkeypatch, failure):
    clock = 0.0
    events = []
    calls = []
    sent = []

    def now():
        return clock

    def sleep(seconds):
        nonlocal clock
        clock = round(clock + seconds, 9)

    class Tracker:
        @property
        def latest_status(self):
            triggered = any(any(rc.channels) for rc in sent)
            if triggered and failure == "stale":
                return OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 0)
            x = .21 if triggered and failure == "drift" else 0.
            generation = int(triggered and failure == "session")
            m = OptiTrackMeasurement(15, round(clock * 20), x, 1., 0., 0., 0., 0., 1.,
                                    True, True, clock, clock, generation)
            return OptiTrackSnapshot(OptiTrackSampleState.VALID, m, 0., m.frame_number)

    class Recorder:
        def check_continuity(self):
            if failure == "recording" and any(any(rc.channels) for rc in sent):
                raise RuntimeError("recording failed")

        def on_dispatch(self, *args):
            calls.append(args)

    @contextmanager
    def flight(*, before_takeoff):
        sleep(.1)
        before_takeoff()
        events.append("takeoff")
        try:
            yield
        finally:
            events.append("land_attempt")

    def feedback(sample, *, on_dispatch_timed):
        try:
            while (rc := sample()) is not None:
                sent.append(rc)
                if any(rc.channels) and failure == "send":
                    on_dispatch_timed(rc, "failed", now(), now())
                    raise OSError("send failed")
                if any(rc.channels) and failure == "interrupt":
                    raise KeyboardInterrupt
                on_dispatch_timed(rc, "completed", now(), now())
                sleep(4.0 if failure == "late" and len(sent) == 1 else .05)
        finally:
            events.append("neutral_attempt")

    monkeypatch.setattr(calibration, "monotonic", now)
    monkeypatch.setattr(optitrack_step, "monotonic", now)
    monkeypatch.setattr(optitrack_step, "sleep", sleep)
    drone = SimpleNamespace(flight=flight, rc_feedback=feedback)
    errors = {"stale": TimeoutError, "drift": RuntimeError, "session": TimeoutError,
              "recording": RuntimeError, "send": OSError, "interrupt": KeyboardInterrupt,
              "late": TimeoutError}
    if failure:
        with pytest.raises(errors[failure]):
            calibration._execute(drone, Tracker(), Recorder(), RC(lr=2))
        assert len(sent) < 52
    else:
        calibration._execute(drone, Tracker(), Recorder(), RC(lr=2))
        assert sent == [RC()] * 16 + [RC(lr=2)] * 8 + [RC()] * 28
        assert len(calls) == 52
    assert events == ["takeoff", "neutral_attempt", "land_attempt"]


@pytest.mark.parametrize("command,confirmed", [(RC(), True), (RC(1, 1), True), (RC(11), True), (RC(2), False)])
def test_invalid_trial_rejected_before_io(tmp_path, command, confirmed):
    output = tmp_path / "trial"
    with pytest.raises(ValueError):
        calibration.run_trial(None, None, output, command=command, ground_confirmed=confirmed)
    assert not output.exists()


def test_runner_wraps_flight_in_recording_context(monkeypatch, tmp_path):
    events = []
    output = tmp_path / "trial"
    recorder = SimpleNamespace(wait_until_ready=lambda: events.append("ready"))

    @contextmanager
    def record(tracker, folder):
        folder.mkdir()
        events.append("record_start")
        yield recorder
        events.append("record_end")

    def execute(drone, tracker, active_recorder, command):
        assert active_recorder is recorder
        events.append("execute")

    def metadata(path, value):
        events.append(value["outcome"])

    monkeypatch.setattr(calibration, "record_calibration", record)
    monkeypatch.setattr(calibration, "_execute", execute)
    monkeypatch.setattr(calibration, "write_optitrack_metadata", metadata)
    drone = SimpleNamespace(check_rc=lambda rc: events.append(rc))
    calibration.run_trial(drone, None, output, command=RC(2), ground_confirmed=True)
    assert events == [RC(2), "record_start", "started", "ready", "execute", "sdk_landing_ack", "record_end"]


@pytest.mark.parametrize("final_trial", [False, True])
def test_menu_calibration_records_one_pulse_and_resumes(monkeypatch, tmp_path, final_trial):
    config = tmp_path / "config.yaml"
    config.write_text("wifi: {enabled: true, ssid: TELLO-test}\n"
                      "drone: {host: 192.168.10.1, min_battery_percent: 50}\n"
                      "optitrack: {rigid_body_id: 15}\n", encoding="utf-8")
    commands = []
    drone = SimpleNamespace(status=lambda: {"battery_percent": 90})
    tracker = SimpleNamespace(latest_status=None)
    folder, identity = calibration.mapping_location(config)
    if final_trial:
        scheduled = [key for key in calibration.TRIAL_KEYS
                     for _ in range(calibration.REPETITIONS)]
        for index, (group, axis, sign) in enumerate(scheduled[:-1]):
            prior = folder / f"session_{index:02}"
            prior.mkdir(parents=True)
            (prior / "fit.json").write_text(json.dumps({
                "status": "candidate_only", "channel": axis, "amplitude_rc": sign * 10,
                "heading_deg": 0 if group == 1 else 90, "heading_group": group,
                "identity": identity, "gain": [0.002, 0, 0] if axis == "lr" else [0, 0, -0.003],
            }), encoding="utf-8")

    def run(drone, tracker, session, *, command, confirm_landing, **kwargs):
        commands.append(command)
        assert kwargs["ground_confirmed"]
        session.mkdir(parents=True)
        confirm_landing()

    monkeypatch.setattr(calibration, "CONFIG", config)
    monkeypatch.setattr(calibration, "drone_wifi", lambda config: nullcontext())
    monkeypatch.setattr(calibration, "OptiTrackDriver", lambda **kwargs: nullcontext(tracker))
    monkeypatch.setattr(calibration, "TelloDriver", lambda **kwargs: nullcontext(drone))
    heading = 90 if final_trial else 0
    axis, sign, gain = ("lr", -1, [0.002, 0, 0]) if final_trial else ("fb", 1, [0, 0, -0.003])
    monkeypatch.setattr(calibration, "_read_pose", lambda *args: SimpleNamespace(yaw=heading))
    monkeypatch.setattr(calibration, "run_trial", run)
    monkeypatch.setattr(calibration, "identify", lambda *args, **kwargs: {
        "status": "candidate_only", "channel": axis, "amplitude_rc": sign * 10,
        "heading_deg": heading, "gain": gain,
    })
    for _ in range(2):
        answers = iter(("PRIPRAVLJENO", "VZLET", "PRISTAL"))
        monkeypatch.setattr("builtins.input", lambda prompt: next(answers))
        calibration.main()

    saved = [json.loads(path.read_text(encoding="utf-8")) for path in folder.glob("session_*/fit.json")]
    if final_trial:
        assert commands == [RC(lr=-10)]
        assert len(saved) == 24
        assert optitrack_step.load_mapping(config) == ((0.002, 0), (0, -0.003))
    else:
        assert commands == [RC(fb=10), RC(fb=10)]
        assert len(saved) == 2
        assert all(fit["heading_group"] == 1 for fit in saved)
        assert not (folder / "mapping.json").exists()

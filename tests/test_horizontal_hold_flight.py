"""Exercise the CLI flight path with simulated SDK packets and a real recorder thread."""

import json
import math
import sys
from contextlib import contextmanager, nullcontext
from threading import Event

import pytest
from djitellopy import tello
from test_handoff_recorder_integration import Tracker
from test_sdk_backend import peer  # noqa: F401

from drone_capture import config, logging_config
from drone_capture.hardware import optitrack, wifi
from drone_capture.hardware import tello as driver
from drone_capture.storage import calibration
from scripts.flight import physical_orbit
from scripts.flight import horizontal_hold as hold
from scripts.diagnostics.analyze_hold_trials import analyze
from drone_capture.flight.horizontal_hold_math import LAND_DRIFT_ACCEL_M_S2, land_travel_s


@pytest.mark.parametrize("options", [
    ["--baseline-only"], ["--baseline-s", "1"], ["--handoff-shadow-height-m", "0.8"],
    ["--kp", "0"], ["--kd", "0"], ["--fl"],
])
def test_launch_requires_explicit_immediate_feedback(options):
    with pytest.raises(SystemExit):
        hold.parse_args(["--launch-return", *options])


def test_launch_plan_never_connects(monkeypatch):
    monkeypatch.setattr(hold, "live", lambda *a, **k: pytest.fail("unexpected flight"))
    monkeypatch.setattr(sys, "argv", ["hold", "--launch-return"])
    hold.main()


@pytest.fixture
def trial(peer, tmp_path, monkeypatch):
    drone, events, responses, clock = peer
    drone._sdk._rc_clock = clock.monotonic
    responses["takeoff"] = None
    tracker = Tracker()
    recorded = Event()
    ground = (1., .9, 2.)
    mode = {"fault": None}
    frame = 0
    elapsed = 0.
    record = calibration.record_calibration

    @contextmanager
    def recording(source, output, *, on_pose, **kwargs):
        def observe(snapshot):
            if on_pose:
                on_pose(snapshot)
            tracker.latest_status = snapshot
            recorded.set()

        with record(source, output, on_pose=observe, **kwargs) as recorder:
            publish(ground)
            yield recorder

    def publish(xyz, valid=True):
        nonlocal frame
        frame += 1
        recorded.clear()
        tracker.push(frame, clock.now, xyz, valid=valid)
        assert recorded.wait(1)

    original_sleep = clock.sleep

    def advance(dt):
        nonlocal elapsed
        if dt > .051:
            advance(dt / 2)
            advance(dt / 2)
            return
        state = tello.drones[drone._sdk.host]
        previous = state["state"]
        original_sleep(dt)
        if not frame:
            return
        if "takeoff" not in events:
            publish(ground)
            return
        if "land" in events:
            return
        fault = mode["fault"]
        # Simulated time since takeoff; RC has no modelled effect on the pose.
        elapsed += dt
        if events[-1] == "takeoff":
            if fault == "low":
                state["state"]["bat"] = 20
            if fault == "stale":
                state["state"] = previous
            # "late_ack" mirrors 17 Dec session 8: ACK 3.7 s after reaching height.
            ack = {"short": .09, "timeout": math.inf, "late_ack": 5.7}.get(fault, 1.)
            if elapsed >= ack:
                state["responses"].append(b"ok")
        # Identity xyzw means the -Z nose points along world -Z and right is +X.
        height = min(.8, elapsed * 1.2)
        offset = min(.10, elapsed * .10)
        if fault == "boundary":
            offset = elapsed
        if fault == "short":
            height = elapsed * 5
        if fault in ("late_ack", "drift"):
            # Persistent uncommanded drift as recorded on 17 Dec (8-9 cm/s).
            offset = .085 * elapsed
        dropout = (fault == "takeoff_dropout" and elapsed >= .5) or (fault == "pd_dropout" and elapsed >= 2)
        publish((1. + offset, .9 + height, 2.), valid=not dropout)

    def answer(prompt):
        if "VZLET" in prompt:
            tracker.push(0, clock.now, ground)
            tracker.latest_status = tracker.queue.get()
            return "VZLET"
        assert "PRISTAL" in prompt and drone.sdk_landing_pending
        assert drone._sdk.host in tello.drones
        events.append("confirmed")
        return "PRISTAL"

    monkeypatch.setattr(config, "load_drone_config", lambda _: {"min_battery": 50})
    monkeypatch.setattr(config, "load_optitrack_config", lambda _: {"rigid_body_id": 15})
    monkeypatch.setattr(hold, "__file__", str(tmp_path / "scripts" / "flight" / "hold.py"))
    monkeypatch.setattr(sys, "platform", "win32")
    monkeypatch.setattr(hold, "monotonic", clock.monotonic)
    monkeypatch.setattr(calibration, "monotonic", clock.monotonic)
    monkeypatch.setattr(hold, "sleep", advance)
    clock.sleep = drone._sdk._sleep = advance
    monkeypatch.setattr(logging_config, "configure_logging", lambda: None)
    monkeypatch.setattr(wifi, "drone_wifi", lambda _: nullcontext())
    monkeypatch.setattr(optitrack, "OptiTrackDriver", lambda **kw: nullcontext(tracker))
    monkeypatch.setattr(driver, "TelloDriver", lambda **kw: drone)
    monkeypatch.setattr(physical_orbit, "_operator_key", lambda: None)
    monkeypatch.setattr(calibration, "record_calibration", recording)
    monkeypatch.setattr("builtins.input", answer)
    return mode, events, tmp_path / "data" / "horizontal_hold"


def test_launch_return_first_tick_and_landing(trial):
    _, events, output = trial
    hold.live(False, hold.HoldSettings(baseline_s=0), launch_return=True)
    session, = output.iterdir()
    report = analyze(session)
    result = json.loads((session / "trial.json").read_text(encoding="utf-8"))
    assert result["operator_confirmed_landed"]
    assert result["reference_xyz_m"] == pytest.approx((1., 1.7, 2.))
    assert result["handoff"]["velocity_xyz_m_s"] == pytest.approx((.1, 0., 0.))
    assert report["airborne_height_m"] == pytest.approx(.8)
    assert report["takeoff_wait_s"] == pytest.approx(1.)
    assert report["return_to_first_rc_ms"] == pytest.approx(0.)
    assert report["rc_calls"] == 80
    assert events[events.index("takeoff") + 1] == "rc -3 0 0 0"
    assert events[-2:] == ["land", "confirmed"]
    # Every new SDK state packet polled during takeoff and PD is kept once for offline review.
    state = result["sdk_state"]
    polled = [s["polled"] for s in state]
    assert len(state) > 80 and polled == sorted(set(polled))
    assert set(state[0]) == {"polled", *hold.SDK_STATE_KEYS}
    assert polled[0] < result["takeoff_authorized_at"] < result["takeoff_returned_at"] < polled[-1]


def test_shadow_does_not_change_airborne_hold(trial):
    _, events, output = trial
    hold.live(False, hold.HoldSettings(baseline_s=0), handoff_shadow_height_m=.85)
    session, = output.iterdir()
    result = json.loads((session / "trial.json").read_text(encoding="utf-8"))
    assert result["reference_xyz_m"] == pytest.approx((1.1, 1.7, 2.))
    assert result["handoff_shadow"]["first_lr_fb"] == [-3, 0]
    assert events[events.index("takeoff") + 1] == "rc 0 0 0 0"
    assert events[-2:] == ["land", "confirmed"]


@pytest.mark.parametrize("reply", [b"error", None])
def test_failed_land_still_requires_physical_confirmation(trial, peer, reply):
    _, events, output = trial
    peer[2]["land"] = reply  # None: no LAND reply within the SDK timeout.
    with pytest.raises(RuntimeError, match="NI potrjen"):
        hold.live(False, hold.HoldSettings(baseline_s=0), launch_return=True)
    assert events[-3:] == ["land", "land", "confirmed"]
    session, = output.iterdir()
    result = json.loads((session / "trial.json").read_text(encoding="utf-8"))
    assert result["outcome"] == "failed" and result["operator_confirmed_landed"]


@pytest.mark.parametrize("fault,reason", [
    ("low", "Low battery"), ("stale", "telemetry stale"), ("timeout", "deadline"),
    ("boundary", "boundary"), ("short", "coherent"),
    ("late_ack", "Projected takeoff drift"), ("takeoff_dropout", "pose|tracking"),
])
def test_takeoff_fault_lands_and_keeps_partial_recording(trial, fault, reason):
    mode, events, output = trial
    mode["fault"] = fault
    with pytest.raises((RuntimeError, TimeoutError), match=reason):
        hold.live(False, hold.HoldSettings(baseline_s=0), launch_return=True)
    session, = output.iterdir()
    assert analyze(session)["rc_calls"] == 0
    # Only the early ACK case reached normal post-ACK landing neutralization.
    cleanup = ["rc 0 0 0 0"] if fault == "short" else []
    assert events[events.index("takeoff"):] == ["takeoff", *cleanup, "land", "confirmed"]
    result = json.loads((session / "trial.json").read_text(encoding="utf-8"))
    assert result["outcome"] == "failed" and result["operator_confirmed_landed"]


def test_late_ack_drift_lands_inside_projected_radius(trial):
    mode, _, output = trial
    mode["fault"] = "late_ack"
    with pytest.raises(RuntimeError, match="Projected takeoff drift"):
        hold.live(False, hold.HoldSettings(baseline_s=0), launch_return=True)
    session, = output.iterdir()
    report = analyze(session)
    result = json.loads((session / "trial.json").read_text(encoding="utf-8"))
    assert result["projected_offset_m"] >= hold.HARD_RADIUS
    # LAND is requested with the LAND travel at the recorded drift speed plus the
    # descent drift margin still in reserve, plus one 50 ms poll of travel.
    t = land_travel_s(.8)
    assert report["recorded_max_offset_m"] < hold.HARD_RADIUS - .085 * (t - .05) - .5 * LAND_DRIFT_ACCEL_M_S2 * t * t
    assert "takeoff_returned_at" not in result


@pytest.mark.parametrize("fault,reason", [
    ("drift", "Projected drift reaches"), ("pd_dropout", "pose|tracking"),
])
def test_control_fault_neutralizes_then_lands(trial, fault, reason):
    mode, events, output = trial
    mode["fault"] = fault
    with pytest.raises((RuntimeError, TimeoutError), match=reason):
        hold.live(False, hold.HoldSettings(baseline_s=0), launch_return=True)
    session, = output.iterdir()
    assert 0 < analyze(session)["rc_calls"] < 80
    assert events[-3:] == ["rc 0 0 0 0", "land", "confirmed"]
    result = json.loads((session / "trial.json").read_text(encoding="utf-8"))
    assert result["outcome"] == "failed" and result["operator_confirmed_landed"]

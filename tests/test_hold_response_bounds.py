"""Synthetic closed-loop trials with known responses; no recorded data or hardware."""
import csv
import json
import math

import numpy as np
import pytest

from scripts.diagnostics.hold_response_bounds import bounds, main, response

GAIN, TAU, DELAY = 0.0129447, 1.2966, 0.2869
ACK, END = 4.0, 8.0


def write_session(path, fb, lr, *, lr_gain=0.0):
    """-Z nose with identity rotation: forward is world -Z, right is world +X."""
    path.mkdir()
    times = np.round(np.arange(ACK, END, 0.05), 3)
    t = np.arange(0.0, 12.0, 1 / 120)
    # Smooth uncommanded drift that accelerates and turns, as recorded on 17 Dec.
    forward = -0.02 * t - 0.01 * t**2 + 0.0006 * t**3
    right = 0.03 * t + 0.002 * t**2
    forward = forward + GAIN * response(t, times, np.asarray(fb(times), float), TAU, DELAY)
    right = right + lr_gain * response(t, times, np.asarray(lr(times), float), TAU, DELAY)
    noise = np.random.default_rng(0).normal(0, 0.0003, (2, len(t)))
    forward, right = forward + noise[0], right + noise[1]
    with (path / "measurements.csv").open("w", newline="") as stream:
        w = csv.writer(stream)
        w.writerow(["frame_number", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw", "tracking_valid",
                    "reported_tracking_valid", "source_timestamp_seconds", "received_monotonic_seconds"])
        for i, ti in enumerate(t):
            # Duplicate one frame and quantize host stamps like Windows monotonic().
            for _ in range(2 if i == 10 else 1):
                w.writerow([i, right[i], 1.7, -forward[i], 0, 0, 0, 1, 1, 1, ti - 100,
                            math.floor((ti + 0.01) / 0.015625) * 0.015625])
    with (path / "commands.csv").open("w", newline="") as stream:
        w = csv.writer(stream)
        w.writerow(["dispatch_monotonic_seconds", "completed_monotonic_seconds",
                    "rc_lr", "rc_fb", "rc_ud", "rc_yaw", "rc_dispatch"])
        for ti, l, f in zip(times, lr(times), fb(times)):
            w.writerow([ti, ti, int(l), int(f), 0, 0, "completed"])
    (path / "trial.json").write_text(json.dumps({"takeoff_returned_at": ACK, "control_ended_at": END}))
    return path


def test_pulse_bounds_fb_gain_and_absent_lr_response(tmp_path):
    session = write_session(tmp_path / "pulse", fb=lambda t: np.where((t >= 5) & (t < 6.5), 10, 0),
                            lr=lambda t: np.full_like(t, -4))
    result = bounds(session)
    assert result["heading_deg"] == pytest.approx(90.)
    fb, lr = result["fb"], result["lr"]
    assert fb["gain_min_m_s_per_rc"] <= GAIN <= fb["gain_max_m_s_per_rc"]
    assert fb["width_vs_fb_fit"] < 1
    # No LR response: the range stays well below the FB fit (session_8 gave 0.34).
    assert lr["commands"] == [-4] and lr["max_abs_vs_fb_fit"] < 0.5


def test_constant_command_against_accelerating_drift_is_not_identified(tmp_path):
    # session_7 pattern: FB +2 for the whole control phase while the drift turns.
    session = write_session(tmp_path / "step", fb=lambda t: np.full_like(t, 2), lr=lambda t: np.zeros_like(t))
    fb = bounds(session)["fb"]
    assert fb["gain_min_m_s_per_rc"] <= GAIN <= fb["gain_max_m_s_per_rc"]
    assert fb["width_vs_fb_fit"] > 1.5


def test_lr_response_is_recovered_when_present(tmp_path):
    session = write_session(tmp_path / "lr", fb=lambda t: np.zeros_like(t),
                            lr=lambda t: np.where(t < 6, -8, 0), lr_gain=GAIN)
    lr = bounds(session)["lr"]
    assert lr["gain_min_m_s_per_rc"] <= GAIN <= lr["gain_max_m_s_per_rc"]
    assert lr["gain_min_m_s_per_rc"] > 0.5 * GAIN


def test_cli_prints_json(tmp_path, capsys):
    session = write_session(tmp_path / "cli", fb=lambda t: np.where(t < 5, 4, 0), lr=lambda t: np.zeros_like(t))
    main([str(session)])
    assert json.loads(capsys.readouterr().out)[0]["session"] == "cli"

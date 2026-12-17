import csv
import json

import pytest

from scripts.diagnostics.analyze_hold_trials import analyze, main

FIELDS = ["received_monotonic_seconds", "x_m", "y_m", "z_m", "tracking_valid", "reported_tracking_valid",
          "rigid_body_id", "session_generation", "frame_number"]


def write_trial(folder, *, commands=True, gap=False):
    (folder / "trial.json").write_text(json.dumps({"ground_xyz_m": [0, 0, 0],
                                                  "reference_xyz_m": [0.2, 0.8, 0], "outcome": "failed"}))
    with (folder / "measurements.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        for i in range(61):
            t = i / 100
            writer.writerow([t, 0.2 * t, 0.8, -0.1 * t, int(not gap or i < 38 or i > 40), 1, 15, 1, i])
    with (folder / "commands.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(["dispatch_monotonic_seconds", "rc_dispatch"])
        if commands:
            writer.writerows([[0.5, "completed"], [0.55, "failed"]])


def test_velocity_and_cadence(tmp_path):
    write_trial(tmp_path)
    report = analyze(tmp_path)
    assert report["pre_first_rc_velocity"]["vx_m_s"] == pytest.approx(0.2)
    assert report["pre_first_rc_velocity"]["vz_m_s"] == pytest.approx(-0.1)
    assert report["rc_interval_median_ms"] == pytest.approx(50)
    assert report["failed_calls"] == 1
    assert report["reference_offset_m"] == pytest.approx(0.2)
    assert report["post_last_rc_max_offset_m"] == pytest.approx((0.12**2 + 0.06**2)**0.5)


def test_gap_does_not_bridge_velocity(tmp_path):
    write_trial(tmp_path, gap=True)
    report = analyze(tmp_path)
    assert report["pose_segments"] == 2
    assert report["pre_first_rc_velocity"] is None


def test_no_commands_preserves_failed_trial(tmp_path):
    write_trial(tmp_path, commands=False)
    report = analyze(tmp_path)
    assert report["rc_calls"] == 0
    assert report["pre_first_rc_velocity"] is None
    assert report["post_last_rc_max_offset_m"] is None
    assert report["recorded_max_offset_m"] > 0


def test_missing_session_reports_error(tmp_path, capsys):
    assert main([str(tmp_path)]) == 1
    assert "analysis_error" in json.loads(capsys.readouterr().out)[0]


def test_unsteered_hover_and_landing_travel(tmp_path):
    # Climb 0.8 m in 1 s, drift +X at 0.1 m/s, ACK at 2 s, control 2-3 s, 2 s descent.
    (tmp_path / "trial.json").write_text(json.dumps({
        "ground_xyz_m": [0, 0, 0], "airborne_height_m": 0.8, "takeoff_authorized_at": 0.0,
        "takeoff_returned_at": 2.0, "control_ended_at": 3.0, "projected_offset_m": 0.52}))
    with (tmp_path / "measurements.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        for i in range(601):
            t = i / 100
            height = min(0.8 * t, 0.8, max(0.0, 0.8 * (5 - t) / 2))
            writer.writerow([t, 0.1 * min(t, 5), height, 0, 1, 1, 15, 1, i])
    with (tmp_path / "commands.csv").open("w", newline="") as f:
        csv.writer(f).writerows([["dispatch_monotonic_seconds", "rc_dispatch"], [2.0, "completed"]])
    report = analyze(tmp_path)
    assert report["hover_reached_s"] == pytest.approx(0.95)
    assert report["unsteered_hover_s"] == pytest.approx(1.05)
    assert report["offset_at_hover_m"] == pytest.approx(0.095)
    assert report["touchdown_after_control_s"] == pytest.approx(1.93)
    assert report["control_end_offset_m"] == pytest.approx(0.3)
    assert report["touchdown_offset_m"] == pytest.approx(0.493)
    assert report["projected_offset_m"] == 0.52


def test_phases_missing_without_timing(tmp_path):
    write_trial(tmp_path)
    report = analyze(tmp_path)
    assert report["unsteered_hover_s"] is None and report["touchdown_offset_m"] is None


def test_unsteered_drift_in_body_axes_against_onboard_estimate(tmp_path):
    # Hover from 1 s, drift -Z at 0.1 m/s until neutral control ends at 4 s; Tello reports 0 dm/s.
    (tmp_path / "trial.json").write_text(json.dumps({
        "ground_xyz_m": [0, 0, 0], "airborne_height_m": 0.8, "takeoff_authorized_at": 0.0,
        "takeoff_returned_at": 2.0, "control_ended_at": 4.0, "reference_yaw_deg": 90.0,
        "sdk_state": [{"polled": 2.0, "vgx": 0, "vgy": 0}, {"polled": 3.0, "vgx": 0, "vgy": 1}]}))
    with (tmp_path / "measurements.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(FIELDS)
        for i in range(401):
            t = i / 100
            writer.writerow([t, 0, min(0.8 * t, 0.8), -0.1 * max(0.0, t - 1), 1, 1, 15, 1, i])
    with (tmp_path / "commands.csv").open("w", newline="") as f:
        csv.writer(f).writerows([["dispatch_monotonic_seconds", "rc_dispatch", "rc_lr", "rc_fb"],
                                 [2.0, "completed", 0, 0], [3.0, "completed", 0, 0]])
    drift = analyze(tmp_path)["unsteered_drift"]
    assert drift["span_s"] == pytest.approx(3.05)
    assert drift["world_speed_m_s"] == pytest.approx(0.1, abs=0.005)
    assert drift["forward_m_s"] == pytest.approx(0.1, abs=0.005) and abs(drift["right_m_s"]) < 0.005
    assert drift["onboard_speed_m_s"] == pytest.approx(0.05)

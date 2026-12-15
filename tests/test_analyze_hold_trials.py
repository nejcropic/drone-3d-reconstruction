import csv
import json

import pytest

from scripts.analyze_hold_trials import analyze, main


def write_trial(folder, *, commands=True, gap=False):
    (folder / "trial.json").write_text(json.dumps({"ground_xyz_m": [0, 0, 0],
                                                  "reference_xyz_m": [0.2, 0.8, 0], "outcome": "failed"}))
    fields = "received_monotonic_seconds x_m y_m z_m tracking_valid reported_tracking_valid rigid_body_id session_generation frame_number".split()
    with (folder / "measurements.csv").open("w", newline="") as f:
        writer = csv.writer(f)
        writer.writerow(fields)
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

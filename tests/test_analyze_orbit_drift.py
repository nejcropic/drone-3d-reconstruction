import csv

import pytest

from scripts.diagnostics.analyze_orbit_drift import analyze
from drone_capture.flight.horizontal_hold_math import FIT_GAIN


def _write(path, header, rows):
    with path.open("w", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(header)
        writer.writerows(rows)


def _flight(tmp_path, speed, fb):
    # Yaw 90 deg: forward is world -Z. Steady motion along the nose for 6 s.
    poses = [(t / 120, -speed * t / 120) for t in range(6 * 120)]
    _write(tmp_path / "poses.csv", ["received_monotonic_seconds", "x_m", "z_m", "tracking_valid"],
           [(t, 0.0, z, 1) for t, z in poses])
    times = [k * 0.05 for k in range(int(5 / 0.05))]
    _write(tmp_path / "flight.csv", ["time", "yaw"], [(t, 90.0) for t in times])
    _write(tmp_path / "rc.csv", ["started", "lr", "fb"], [(t - 1, 0, fb) for t in times])
    return analyze(tmp_path)


def test_uncommanded_motion_is_reported_as_bias(tmp_path):
    report = _flight(tmp_path, 0.10, 0)
    control = [s for s in report["samples"] if not s["landing"]]
    assert all(s["forward"] == pytest.approx(0.10, abs=1e-6) and abs(s["right"]) < 1e-6 for s in control)
    assert report["max_control_bias_m_s"] == pytest.approx(0.10, abs=1e-6)


def test_commanded_steady_motion_has_no_bias(tmp_path):
    report = _flight(tmp_path, 10 * FIT_GAIN, 10)
    assert report["max_control_bias_m_s"] == pytest.approx(0.0, abs=1e-6)
    assert report["authority_m_s"] == pytest.approx(10 * FIT_GAIN)

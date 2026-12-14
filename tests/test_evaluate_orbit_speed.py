import pytest

from drone_capture.trajectory import CaptureWaypoint
from scripts.evaluate_orbit_speed import run_trial, summarize


def test_trial_reuses_orbit_and_reports_metrics():
    points = [CaptureWaypoint(x, 1, 0, 1, 0, True) for x in (0, 0.05, 0.1)]
    result = run_trial(points, 0.024, "nominal", 0)
    assert result["synthetic"] is True
    assert result["planned_views"] == 3
    assert 0 <= result["saved_views"] <= 3
    assert 0 <= result["rc_limit_fraction"] <= 1
    assert result["tracking_peak_mm"] >= result["tracking_rmse_mm"]


def test_summary_retains_failures_and_excludes_missing_metrics():
    base = dict(speed_m_s=0.024, scenario="nominal", path_duration_s=12, planned_views=3,
                saved_views=3, outcome="completed", settled=True, tracking_rmse_mm=2,
                tracking_peak_mm=4, tracking_yaw_rmse_deg=1, tail_peak_mm=1, rc_limit_fraction=0.2)
    aborted = dict(base, saved_views=1, outcome="aborted", settled=False, tracking_rmse_mm=None,
                   tracking_peak_mm=None, tracking_yaw_rmse_deg=None, tail_peak_mm=None)
    row, = summarize([base, aborted])
    assert row["completed"] == row["aborted"] == row["settled"] == 1
    assert row["saved_min"] == 1 and row["saved_mean"] == 2
    assert row["rmse_mean_mm"] == 2 and row["rc_limit_fraction_mean"] == pytest.approx(0.2)


def test_adaptive_summary_keeps_aborted_durations_separate():
    from scripts.evaluate_adaptive_orbit import summarize as paired

    points = [CaptureWaypoint(x, 1, 0, 1, 0, True) for x in (0, .05)]
    fixed = run_trial(points, .024, "nominal", 0)
    aborted = dict(fixed, adaptive=True, outcome="aborted", actual_duration_s=None)
    a, b = paired([fixed, aborted])
    assert a["actual_duration_mean_s"] == fixed["path_duration_s"]
    assert b["actual_duration_mean_s"] is None and b["aborted"] == 1

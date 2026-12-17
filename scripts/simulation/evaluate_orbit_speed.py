"""Compare offline orbit durations and geometric capture acceptance; never fly hardware."""

import csv
from datetime import datetime
from pathlib import Path
from statistics import fmean
from tempfile import TemporaryDirectory

from drone_capture.config import load_trajectory_config
from drone_capture.trajectory import plan_capture_trajectory
from scripts.simulation.simulate_orbit import run_orbit

ROOT = Path(__file__).resolve().parents[2]
SPEEDS = (0.024, 0.030, 0.036, 0.048, 0.060, 0.090)
# Command delays in 50 ms ticks. Gains are scenario assumptions, not calibration.
SCENARIOS = {
    "nominal": dict(limit=20, horizontal_gain=1.0, yaw_gain=1.0, delay_ticks=2),
    "weak": dict(limit=20, horizontal_gain=0.5, yaw_gain=0.7, delay_ticks=5),
    "high_delayed": dict(limit=20, horizontal_gain=4.16, yaw_gain=1.7, delay_ticks=8),
    "limited": dict(limit=10, horizontal_gain=1.0, yaw_gain=1.0, delay_ticks=2),
}


def run_trial(points, speed, scenario, seed, *, adaptive=False):
    settings = SCENARIOS[scenario]
    with TemporaryDirectory() as folder:
        result = run_orbit(points, Path(folder) / "orbit", speed_m_s=speed, seed=seed, adaptive=adaptive, **settings)
    return dict(speed_m_s=speed, scenario=scenario, seed=seed, **settings, **result)


def _metric(runs, name, aggregate=fmean):
    values = [r[name] for r in runs if r[name] is not None]
    return aggregate(values) if values else None


def summarize(rows):
    groups = {}
    for row in rows:
        groups.setdefault((row["speed_m_s"], row["scenario"]), []).append(row)
    for (speed, scenario), runs in groups.items():
        yield dict(speed_m_s=speed, scenario=scenario, trials=len(runs),
                   duration_s=runs[0]["path_duration_s"],
                   completed=sum(r["outcome"] == "completed" for r in runs),
                   aborted=sum(r["outcome"] == "aborted" for r in runs),
                   settled=sum(r["settled"] for r in runs),
                   saved_min=min(r["saved_views"] for r in runs), planned_views=runs[0]["planned_views"],
                   saved_mean=fmean(r["saved_views"] for r in runs),
                   rmse_mean_mm=_metric(runs, "tracking_rmse_mm"),
                   peak_max_mm=_metric(runs, "tracking_peak_mm", max),
                   yaw_rmse_mean_deg=_metric(runs, "tracking_yaw_rmse_deg"),
                   tail_max_mm=_metric(runs, "tail_peak_mm", max),
                   rc_limit_fraction_mean=_metric(runs, "rc_limit_fraction"))


def _write(path, rows):
    rows = list(rows)
    with path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def main():
    points = tuple(plan_capture_trajectory(**load_trajectory_config(ROOT / "config.yaml")))
    output = ROOT / "data/simulated_orbit_speed" / f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
    output.mkdir(parents=True, exist_ok=False)
    rows = []
    for speed in SPEEDS:
        for scenario in SCENARIOS:
            for seed in range(3):
                rows.append(run_trial(points, speed, scenario, seed))
    _write(output / "runs.csv", rows)
    summary = list(summarize(rows))
    _write(output / "summary.csv", summary)
    for row in summary:
        print(row)
    print(output)


if __name__ == "__main__":
    main()

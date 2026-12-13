"""Compare fixed and adaptive reference clocks using the same offline model."""

from datetime import datetime
from statistics import fmean

from drone_capture.config import load_trajectory_config
from drone_capture.trajectory import plan_capture_trajectory
from scripts.evaluate_orbit_speed import ROOT, SCENARIOS, _write, run_trial

SPEEDS = (0.036,)


def summarize(rows):
    groups = {}
    for row in rows:
        key = row["speed_m_s"], row["scenario"], row["adaptive"]
        groups.setdefault(key, []).append(row)
    for (speed, scenario, adaptive), runs in groups.items():
        def mean(name):
            values = [r[name] for r in runs if r[name] is not None]
            return fmean(values) if values else None

        yield dict(speed_m_s=speed, scenario=scenario, adaptive=adaptive, trials=len(runs),
                   completed=sum(r["outcome"] == "completed" for r in runs),
                   aborted=sum(r["outcome"] == "aborted" for r in runs),
                   saved_min=min(r["saved_views"] for r in runs),
                   planned_views=runs[0]["planned_views"],
                   actual_duration_mean_s=mean("actual_duration_s"),
                   elapsed_mean_s=mean("elapsed_s"),
                   rmse_mean_mm=mean("tracking_rmse_mm"),
                   yaw_rmse_mean_deg=mean("tracking_yaw_rmse_deg"),
                   rc_limit_fraction_mean=mean("rc_limit_fraction"))


def evaluate(points, output):
    points = tuple(points)
    output.mkdir(parents=True, exist_ok=False)
    rows = []
    for speed in SPEEDS:
        for scenario in SCENARIOS:
            for adaptive in (False, True):
                for seed in range(3):
                    rows.append(run_trial(points, speed, scenario, seed, adaptive=adaptive))
    _write(output / "runs.csv", rows)
    summary = list(summarize(rows))
    _write(output / "summary.csv", summary)
    return summary


def main():
    points = plan_capture_trajectory(**load_trajectory_config(ROOT / "config.yaml"))
    output = ROOT / "data/simulated_adaptive_orbit" / f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
    for row in evaluate(points, output):
        print(row)
    print(output)


if __name__ == "__main__":
    main()

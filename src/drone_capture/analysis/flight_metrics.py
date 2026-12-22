"""Tracking, saturation and loop metrics of one recorded closed-loop flight."""

import csv
import math
from pathlib import Path

import numpy as np

SETTLED_M = 0.05
SETTLED_S = 2.0


def _rows(path):
    if not Path(path).is_file():
        return []
    with Path(path).open(encoding="utf-8", newline="") as stream:
        return [row for row in csv.DictReader(stream) if None not in row.values()]


def _summary(values):
    values = np.asarray(values, dtype=float)
    if not len(values):
        return {"rmse": None, "median_abs": None, "p95_abs": None, "max_abs": None}
    size = np.abs(values)
    return {"rmse": float(np.sqrt(np.mean(size ** 2))), "median_abs": float(np.median(size)),
            "p95_abs": float(np.percentile(size, 95)), "max_abs": float(size.max())}


def flight_metrics(folder, *, rc_limit=None, center_xz=None):
    """Metrics of the closed-loop rows. None means not measured, never zero."""
    rows, commands = _rows(Path(folder) / "flight.csv"), _rows(Path(folder) / "rc.csv")
    if not rows:
        return {"controlled_rows": 0}
    elapsed = np.array([float(row["elapsed"]) for row in rows])
    valid = np.array([row["tracking_valid"] == "True" for row in rows])
    good = [row for row, ok in zip(rows, valid) if ok]
    offset = np.array([[float(row[a]) - float(row[a + "_ref"]) for a in "xyz"] for row in good]).reshape(-1, 3)
    horizontal = np.hypot(offset[:, 0], offset[:, 2])
    orbit = np.array([row["phase"] == "orbit" for row in good], dtype=bool)
    result = {
        "controlled_rows": len(rows), "controlled_duration_s": float(elapsed[-1] - elapsed[0]),
        "position_error_m": _summary([float(row["position_error_m"]) for row in good]),
        "horizontal_error_m": _summary(horizontal), "height_error_m": _summary(offset[:, 1]),
        "yaw_error_deg": _summary([float(row["yaw_error_deg"]) for row in good]),
        "orbit_position_error_m": _summary([float(r["position_error_m"]) for r, o in zip(good, orbit) if o]),
        "orbit_yaw_error_deg": _summary([float(r["yaw_error_deg"]) for r, o in zip(good, orbit) if o]),
    }
    if center_xz is not None and orbit.any():
        def radius(row, suffix):
            return math.hypot(float(row["x" + suffix]) - center_xz[0], float(row["z" + suffix]) - center_xz[1])

        result["orbit_radial_error_m"] = _summary([radius(r, "") - radius(r, "_ref") for r, o in zip(good, orbit) if o])
    # Settled: horizontal error stays small for a while. Afterwards the largest error shows overshoot and upsets.
    times, start, settled = elapsed[valid], None, None
    for t, error in zip(times, horizontal):
        start = None if error > SETTLED_M else t if start is None else start
        if start is not None and t - start >= SETTLED_S:
            settled = start
            break
    result["settling_time_s"] = None if settled is None else float(settled - elapsed[0])
    result["max_horizontal_error_after_settling_m"] = None if settled is None else float(horizontal[times >= settled].max())
    if rc_limit and commands:
        sticks = np.array([[abs(float(row[c])) for c in ("lr", "fb", "ud", "yaw")] for row in commands])
        result["rc_saturated_fraction"] = {c: float(f) for c, f in zip(("lr", "fb", "ud", "yaw"),
                                                                        np.mean(sticks >= rc_limit, axis=0))}
    period = np.diff(elapsed)
    ages = [float(row["pose_age"]) for row in good if row["pose_age"]]
    gaps, begin = [], None
    for t, ok in zip(elapsed, valid):
        if ok and begin is not None:
            gaps.append(t - begin)
        begin = None if ok else t if begin is None else begin
    battery = [float(row["battery_percent"]) for row in rows if row.get("battery_percent")]
    speed = [float(row["speed_scale"]) for row in good if row.get("speed_scale")]
    result.update(
        loop_period_s={"median": float(np.median(period)), "p95": float(np.percentile(period, 95)),
                       "max": float(period.max())} if len(period) else None,
        tracking_valid_fraction=float(valid.mean()), tracking_gaps=len(gaps),
        longest_tracking_gap_s=float(max(gaps, default=0.0)),
        max_pose_age_s=max(ages, default=None),
        battery_used_percent=battery[0] - battery[-1] if battery else None,
        mean_speed_scale=float(np.mean(speed)) if speed else None,
    )
    return result

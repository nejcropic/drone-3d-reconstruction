"""Replay Jan's recorded orbit and log hypothetical decisions without hardware."""

import argparse
from collections import Counter
import csv
import json
import math
from pathlib import Path


MAX_POSE_AGE_S = 0.080
RECOVERY_SAMPLES = 3
SPEED_SCALES = {"normal": 1.0, "slow": 0.5, "hold": 0.0}
# Columns are the slowdown and recovery thresholds, in metres or degrees.
ERROR_LIMITS = {
    "radial_error": (0.025, 0.020),
    "height_error": (0.040, 0.030),
    "yaw_error": (15.0, 12.0),
}


def replay(rows):
    state, streak = "normal", 0
    last_elapsed = last_pose = -math.inf
    for row in rows:
        elapsed = float(row["elapsed"])
        if not math.isfinite(elapsed) or elapsed <= last_elapsed:
            raise ValueError("Control samples must have strictly increasing elapsed times.")
        last_elapsed = elapsed
        age = float(row["pose_age"] or "nan")
        errors = {
            "radial_error": abs(float(row["radial_error"] or "nan")),
            "height_error": abs(float(row["ey"] or "nan")),
            "yaw_error": abs((float(row["yaw"] or "nan") - float(row["yaw_ref"] or "nan") + 180) % 360 - 180),
        }
        tracking_valid = row["tracking_valid"].casefold() == "true"
        if not tracking_valid or not all(map(math.isfinite, errors.values())):
            reason = "invalid_tracking"
        elif not 0 <= age <= MAX_POSE_AGE_S:
            reason = "stale_pose"
        else:
            reason = ""

        if reason:
            state, streak = "hold", 0
        else:
            # The archive has no frame ID. Recover the receive time from tick time and pose age.
            pose_time = round(elapsed - age, 6)
            new_pose = pose_time > last_pose
            last_pose = max(last_pose, pose_time)
            exceeded = "+".join(name for name, error in errors.items() if error >= ERROR_LIMITS[name][0])
            settled = all(error <= ERROR_LIMITS[name][1] for name, error in errors.items())
            if state == "hold":
                streak += new_pose
                reason = "reacquiring"
                if streak == RECOVERY_SAMPLES:
                    state, streak = ("normal" if settled else "slow"), 0
                    reason = exceeded or "tracking_recovered"
            elif exceeded:
                state, streak, reason = "slow", 0, exceeded
            elif state == "slow":
                streak = streak + new_pose if settled else 0
                reason = "settling" if settled else "hysteresis"
                if streak == RECOVERY_SAMPLES:
                    state, streak, reason = "normal", 0, "errors_recovered"
            else:
                reason = "within_limits"

        yield {
            "elapsed_s": elapsed,
            "scenario_event": row.get("scenario_event", ""),
            "tracking_valid": tracking_valid,
            "pose_age_s": row["pose_age"],
            "radial_error_m": errors["radial_error"],
            "height_error_m": errors["height_error"],
            "yaw_error_deg": errors["yaw_error"],
            "state": state,
            "reason": reason,
            "recovery_streak": streak,
            "speed_scale": SPEED_SCALES[state],
            "capture_allowed": state != "hold",
        }


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    source = Path("_old").resolve()
    output = args.output.resolve()
    if output == source or source in output.parents:
        parser.error("Output must be outside the archive.")

    with (source / "REZULTATI/finalni_let_2_9_1.csv").open(encoding="utf-8-sig", newline="") as stream:
        flight = list(csv.DictReader(stream))
    capture_path = source / "DATASET/capture_20260826_172530/capture_metadata.csv"
    with capture_path.open(encoding="utf-8-sig", newline="") as stream:
        captures = {float(row["circle_elapsed_s"]): row["filename"] for row in csv.DictReader(stream)
                    if row["write_success"].casefold() == "true"}
    if not flight or not captures.keys() <= {float(row["elapsed"]) for row in flight}:
        raise ValueError("Archive captures must match recorded control samples.")

    injected = flight.copy()
    injected[80] = dict(flight[80], tracking_valid="False", scenario_event="injected_invalid_tracking")
    injected[240] = dict(flight[240], pose_age="0.100", scenario_event="injected_stale_pose")
    output.mkdir(parents=True, exist_ok=False)
    report = {}
    for scenario, rows in (("recorded", flight), ("injected", injected)):
        decisions = list(replay(rows))
        for decision in decisions:
            decision["archived_capture"] = captures.get(decision["elapsed_s"], "")
        with (output / f"{scenario}.csv").open("w", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(decisions[0]))
            writer.writeheader()
            writer.writerows(decisions)
        report[scenario] = {
            "states": Counter(item["state"] for item in decisions),
            "reasons": Counter(item["reason"] for item in decisions),
            "capture_states": Counter(item["state"] for item in decisions if item["archived_capture"]),
            "blocked_archived_captures": [item["archived_capture"] for item in decisions
                                          if item["archived_capture"] and not item["capture_allowed"]],
        }
    summary = {
        "max_pose_age_s": MAX_POSE_AGE_S,
        "recovery_samples": RECOVERY_SAMPLES,
        "speed_scales": SPEED_SCALES,
        "slowdown_and_recovery_limits": ERROR_LIMITS,
        "scenarios": report,
    }
    text = json.dumps(summary, indent=2) + "\n"
    (output / "summary.json").write_text(text, encoding="utf-8")
    print(text, end="")


if __name__ == "__main__":
    main()

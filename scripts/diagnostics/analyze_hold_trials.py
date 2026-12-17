"""Offline diagnostics for recorded horizontal hold trials. No hardware imports."""

import argparse
import csv
import json
import math
from pathlib import Path
from statistics import mean, median


def _rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def _number(value):
    number = float(value)
    if not math.isfinite(number):
        raise ValueError("Non-finite measurement")
    return number


def _xyz(values):
    x, y, z = map(_number, values)
    return x, y, z


def _xz_distance(a, b):
    return math.hypot(a[0] - b[0], a[2] - b[2])


def _segments(rows):
    """Split at invalid, reordered, changed-session or >100 ms gaps."""
    segments, current = [], []
    for row in rows:
        try:
            if row["tracking_valid"] != "1" or row["reported_tracking_valid"] != "1":
                raise ValueError("invalid tracking")
            t = _number(row["received_monotonic_seconds"])
            xyz = _xyz(row[k] for k in ("x_m", "y_m", "z_m"))
            identity = (int(row["rigid_body_id"]), int(row["session_generation"]))
            frame = int(row["frame_number"])
        except (ValueError, KeyError, TypeError):
            if current:
                segments.append(current)
            current = []
            continue
        if current:
            pt, _, pi, pf = current[-1]
            if identity != pi or frame <= pf or not 0 <= t - pt <= 0.1:
                segments.append(current)
                current = []
        current.append((t, xyz, identity, frame))
    if current:
        segments.append(current)
    return segments


def _velocity_before(segments, event, window=0.4):
    # A fit must use a single continuous segment adjacent to the event.
    candidates = [s for s in segments if s[0][0] <= event and s[-1][0] >= event - 0.1]
    if len(candidates) != 1:
        return None
    unique = {t: p for t, p, _, _ in candidates[0] if event - window <= t <= event}
    points = sorted(unique.items())
    if len(points) < 3 or points[-1][0] - points[0][0] < window / 2:
        return None
    times = [t - event for t, _ in points]
    center = mean(times)
    denom = sum((t - center) ** 2 for t in times)
    velocity = [sum((t - center) * p[i] for t, (_, p) in zip(times, points)) / denom for i in (0, 2)]
    return {"vx_m_s": velocity[0], "vz_m_s": velocity[1], "speed_m_s": math.hypot(*velocity),
            "samples": len(points), "span_s": times[-1] - times[0]}


def _phases(points, ground, trial):
    """Unsteered hover before the takeoff ACK and travel from control end to touchdown."""
    result = dict.fromkeys(("hover_reached_s", "unsteered_hover_s", "offset_at_hover_m",
                            "touchdown_after_control_s", "control_end_offset_m", "touchdown_offset_m"))
    if ground is None:
        return result

    def first(start, predicate):
        return next(((t, p) for t, p, _, _ in points if t >= start and predicate(p)), (None, None))

    authorized, returned = trial.get("takeoff_authorized_at"), trial.get("takeoff_returned_at")
    height, ended = trial.get("airborne_height_m"), trial.get("control_ended_at")
    if None not in (authorized, returned, height):
        t, p = first(authorized, lambda p: p[1] - ground[1] >= 0.95 * height)
        if t is not None and t <= returned:
            result.update(hover_reached_s=t - authorized, unsteered_hover_s=returned - t,
                          offset_at_hover_m=_xz_distance(p, ground))
    if ended is not None:
        _, end = first(ended, lambda p: True)
        # 3 cm above the launch pose; recorded resting heights were within 1.1 cm.
        t, p = first(ended, lambda p: p[1] - ground[1] < 0.03)
        if end is not None and t is not None:
            result.update(touchdown_after_control_s=t - ended, control_end_offset_m=_xz_distance(end, ground),
                          touchdown_offset_m=_xz_distance(p, ground))
    return result


def _unsteered_drift(segments, trial, phases, commands):
    """Drift without horizontal RC, in world and body axes, against the Tello's own vgx/vgy."""
    authorized, hover = trial.get("takeoff_authorized_at"), phases["hover_reached_s"]
    if None in (authorized, hover):
        return None
    start = authorized + hover
    steered = [_number(r["dispatch_monotonic_seconds"]) for r in commands
               if _number(r.get("rc_lr") or 0) or _number(r.get("rc_fb") or 0)]
    end = min([trial.get("control_ended_at") or math.inf, *steered])
    if not math.isfinite(end) or end - start < 1.0:
        return None
    velocity = _velocity_before(segments, end, window=end - start)
    if velocity is None:
        return None
    result = {"span_s": end - start, "world_speed_m_s": velocity["speed_m_s"],
              "vx_m_s": velocity["vx_m_s"], "vz_m_s": velocity["vz_m_s"]}
    yaw = trial.get("reference_yaw_deg")
    if yaw is not None:
        # Same body axes as _PoseHold: forward (cos, -sin), right (sin, cos) in world X/Z.
        c, s = math.cos(math.radians(yaw)), math.sin(math.radians(yaw))
        result.update(yaw_deg=yaw, forward_m_s=velocity["vx_m_s"] * c - velocity["vz_m_s"] * s,
                      right_m_s=velocity["vx_m_s"] * s + velocity["vz_m_s"] * c)
    states = [state for state in trial.get("sdk_state", [])
              if start <= state["polled"] <= end and None not in (state.get("vgx"), state.get("vgy"))]
    if states:
        # SDK vgx/vgy are integer dm/s.
        result["onboard_speed_m_s"] = median(0.1 * math.hypot(st["vgx"], st["vgy"]) for st in states)
    return result


def analyze(session):
    session = Path(session)
    trial = json.loads((session / "trial.json").read_text(encoding="utf-8-sig"))
    rows = _rows(session / "measurements.csv")
    segments = _segments(rows)
    points = [p for segment in segments for p in segment]
    ground = _xyz(trial["ground_xyz_m"]) if trial.get("ground_xyz_m") is not None else None
    reference = _xyz(trial["reference_xyz_m"]) if trial.get("reference_xyz_m") is not None else None
    commands = _rows(session / "commands.csv")
    starts = [_number(row["dispatch_monotonic_seconds"]) for row in commands]
    if any(b <= a for a, b in zip(starts, starts[1:])):
        raise ValueError("Unordered command timestamps")
    intervals = [(b - a) * 1000 for a, b in zip(starts, starts[1:])]
    authorized = trial.get("takeoff_authorized_at")
    returned = trial.get("takeoff_returned_at")
    result = {"session": session.name, "outcome": trial.get("outcome"), "error": trial.get("error"),
              "launch_return": trial.get("launch_return", False),
              "takeoff_wait_s": returned - authorized if None not in (authorized, returned) else None,
              "return_to_first_rc_ms": (starts[0] - returned) * 1000 if starts and returned is not None else None,
              "airborne_offset_m": trial.get("airborne_offset_m"),
              "airborne_height_m": trial.get("airborne_height_m"),
              "pose_rows": len(rows), "valid_pose_rows": len(points), "pose_segments": len(segments),
              "rc_calls": len(commands), "failed_calls": sum(r["rc_dispatch"] == "failed" for r in commands),
              "rc_interval_median_ms": median(intervals) if intervals else None,
              "rc_interval_max_ms": max(intervals, default=None),
              "reference_offset_m": _xz_distance(reference, ground) if reference and ground else None,
              "recorded_max_offset_m": max((_xz_distance(p, ground) for _, p, _, _ in points), default=None)
              if ground else None,
              "pre_first_rc_velocity": _velocity_before(segments, starts[0]) if starts else None,
              "post_last_rc_max_offset_m": max((_xz_distance(p, ground) for t, p, _, _ in points
                                                if starts and t >= starts[-1]), default=None) if ground else None,
              "projected_offset_m": trial.get("projected_offset_m"),
              **_phases(points, ground, trial),
              "pd": trial.get("pd"), "baseline": trial.get("baseline")}
    result["unsteered_drift"] = _unsteered_drift(segments, trial, result, commands)
    result["limitations"] = ["RC times describe host calls, not delivery or actuation.",
                             "Recorded offsets may include landing or later movement; not stopping distance.",
                             "Hover and touchdown use height thresholds, not SDK or motor state.",
                             "No causal inference, flight approval or controller tuning is performed."]
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", type=Path, nargs="+")
    args = parser.parse_args(argv)
    reports = []
    for session in args.sessions:
        try:
            reports.append(analyze(session))
        except (OSError, ValueError, KeyError, TypeError, csv.Error) as exc:
            reports.append({"session": str(session), "analysis_error": str(exc)})
    print(json.dumps(reports, indent=2, allow_nan=False))
    return int(any("analysis_error" in report for report in reports))


if __name__ == "__main__":
    raise SystemExit(main())

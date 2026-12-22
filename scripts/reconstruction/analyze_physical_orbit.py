"""Select observed views and attempt sparse reconstruction after a physical session."""

import argparse
import csv
import hashlib
import json
import math
import shutil
from collections import Counter
from itertools import pairwise
from pathlib import Path
from statistics import fmean, median

import cv2
import numpy as np

from drone_capture.analysis._trajectory_chart import write_trajectory
from drone_capture.analysis.flight_metrics import flight_metrics
from drone_capture.analysis.selection import (SELECTED, SelectionSettings, frame_quality, missing_views,
                                               object_region, select_interval, select_views)
from drone_capture.capture.calibration import load_calibration
from drone_capture.trajectory import _angle_delta
from scripts.reconstruction import offline_colmap
from scripts.reconstruction.process_orbit import fingerprint
from scripts.reconstruction.synchronize_video import pose_timeline


def _rows(path):
    if path.exists():
        with path.open(encoding="utf-8", newline="") as stream:
            for row in csv.DictReader(stream):
                if None not in row.values():
                    yield row


def _angle(position, center):
    x, _, z = position
    return math.degrees(math.atan2(z - center[1], x - center[0])) % 360


def _tracking(folder, output, center):
    samples, distances, errors, angles = [], [], [], []
    for row in _rows(folder / "flight.csv"):
        position = None
        if row["tracking_valid"] == "True":
            position = tuple(float(row[k]) for k in "xyz")
            distances.append(float(row["position_error_m"]))
            errors.append(float(row["yaw_error_deg"]))
            if row["phase"] == "orbit":
                angles.append(_angle(position, center))
        samples.append((float(row["elapsed"]), position))
    if distances:
        write_trajectory(samples, output / "trajectory.html")
    progress = sum(_angle_delta(b, a) for a, b in pairwise(angles))

    def rms(values):
        return math.sqrt(fmean(v * v for v in values)) if values else None

    return {
        "position_rmse_m": rms(distances),
        "yaw_rmse_deg": rms(errors),
        "tracking_valid_fraction": len(distances) / len(samples) if samples else None,
        "measured_sweep_deg": progress if angles else None,
        "orbit_completed": progress >= 360 if angles else None,
    }


def _bearing_error(pose, center, nose_axis):
    """Object bearing to the right of the nose (deg) and horizontal distance (m)."""
    x, y, z, w = pose.quaternion_xyzw
    fx, fz = ((1 - 2 * (y * y + z * z), 2 * (x * z - w * y)) if nose_axis == "+X"
              else (-2 * (x * z + w * y), 2 * (x * x + y * y) - 1))
    dx, dz = center[0] - pose.position_m[0], center[1] - pose.position_m[2]
    return math.degrees(math.atan2(-dx * fz + dz * fx, dx * fx + dz * fz)), math.hypot(dx, dz)


def _candidates(folder, session, timeline, delay, focal):
    """Score every saved frame. Frames rejected before scoring keep their reason."""
    settings = session["settings"]
    center = settings["center_xz_m"]
    start, end = session.get("control_start", -math.inf), session.get("control_end", math.inf)
    stamps = {}
    for row in _rows(folder / "frames.csv"):
        try:
            stamp = float(row["observed_monotonic_seconds"])
            if math.isfinite(stamp):
                stamps[row["filename"]] = stamp
        except (KeyError, ValueError):
            continue
    seen = set()
    for path in sorted((folder / "frames").glob("*.jpg")):
        observed = stamps.get(path.name)
        item = dict.fromkeys(VIEW_FIELDS)
        item.update(filename=path.name, observed_monotonic_seconds=observed, pose_matched=False)
        if observed is not None and not start <= observed <= end:
            item["rejected"] = "outside_control"
            yield item
            continue
        try:
            data = path.read_bytes()
            image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE) if data else None
        except (OSError, cv2.error):
            image = None
        digest = hashlib.sha256(data).digest() if image is not None else None
        if image is None or digest in seen:
            item["rejected"] = "unreadable" if image is None else "duplicate"
            yield item
            continue
        seen.add(digest)
        match = timeline.match(observed, relative_delay_seconds=delay) if timeline and observed is not None else None
        region = None
        if match:
            item.update(pose_matched=True, bracket_seconds=match.bracket_seconds, height_m=match.pose.position_m[1],
                        estimated_body_angle_deg=_angle(match.pose.position_m, center))
            if settings.get("nose_axis"):
                bearing, distance = _bearing_error(match.pose, center, settings["nose_axis"])
                region = object_region(image.shape, bearing_error_deg=bearing, distance_m=distance,
                                       radius_m=settings.get("object_radius_m"), focal_px=focal)
                item.update(object_bearing_deg=bearing, object_distance_m=distance, object_in_view=region is not None)
        item["angle_deg"] = item["estimated_body_angle_deg"]
        item.update(frame_quality(image, region))
        yield item


VIEW_FIELDS = ("filename", "observed_monotonic_seconds", "selected", "decision", "sharpness",
               "relative_contrast_sharpness", "features_per_mpx", "clipped_fraction", "frozen_rows",
               "estimated_body_angle_deg", "height_m", "object_bearing_deg", "object_distance_m", "object_in_view",
               "pose_matched",
               "bracket_seconds")


def _planned_heights(session):
    """Heights of the flight plan mapped to their Y in the recorded poses."""
    def heights(options):
        return options.get("heights_y_m") or ([options["height_y_m"]] if "height_y_m" in options else [])
    planned = heights(session["settings"])
    return dict(zip(planned, heights(session.get("flight_settings") or session["settings"])))


def _select(folder, output, session, result, delay, strategy, focal, count, source_clock):
    try:
        timeline, _ = pose_timeline(folder / "poses.csv", source_clock=source_clock)
    except (OSError, ValueError, TypeError, KeyError) as error:
        result["pose_error"] = str(error)
        timeline = None
    items = list(_candidates(folder, session, timeline, delay, focal))
    settings = SelectionSettings()
    if strategy == "views":
        selected, settings = select_views(items)
    else:
        selected = select_interval(items, count)
    images = output / "images"
    images.mkdir()
    for item in items:
        item["selected"] = item["decision"] == SELECTED
        if item["selected"]:
            shutil.copyfile(folder / "frames" / item["filename"], images / item["filename"])
    with (output / "views.csv").open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=VIEW_FIELDS, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(items)
    decisions = Counter(item["decision"] for item in items)
    times = sorted(i["observed_monotonic_seconds"] for i in items if i["observed_monotonic_seconds"] is not None)
    angles = sorted(i["estimated_body_angle_deg"] for i in selected if i["pose_matched"])
    coverage = None
    if angles:
        coverage = 360 - max(b - a for a, b in zip(angles, [*angles[1:], angles[0] + 360]))
    sharpness = [i["relative_contrast_sharpness"] for i in selected]
    scored = [i for i in items if i.get("rejected") not in ("outside_control", "unreadable", "duplicate")]
    result.update(
        recording_available=bool(items),
        selection_strategy=strategy,
        view_step_deg=settings.view_step_deg if strategy == "views" else None,
        max_recorded_frame_gap_s=max((b - a for a, b in pairwise(times)), default=None),
        frames_during_control=len(items) - decisions["outside_control"] if "control_start" in session else None,
        unreadable_frames=decisions["unreadable"],
        exact_duplicates=decisions["duplicate"],
        distinct_frames=len(scored),
        pose_matches=sum(i["pose_matched"] for i in items),
        decisions=dict(sorted(decisions.items())),
        usable_images=len(selected),
        object_in_view=sum(i["object_in_view"] is True for i in items),
        selected_without_pose=len(selected) - len(angles),
        angular_coverage_deg=coverage,
        median_selected_sharpness=median(sharpness) if sharpness else None,
        missing_views=missing_views(items, _planned_heights(session)) if strategy == "views" else None,
        synchronization="estimated rigid-body pose at host observation minus assumed delay",
        assumed_delay_seconds=delay,
    )


def analyze(folder, output, *, delay=None, select_only=False, strategy="views", calibration=None, count=72):
    """strategy "views" judges and spreads the images; "interval" is the constant-interval baseline.

    delay defaults to the measured delay of the calibration. Without either it is assumed zero and
    reported as such: 0.1 s is 2 mm at the orbit speed, enough for selection but not for metric poses.
    """
    if delay is not None and not math.isfinite(delay):
        raise ValueError("Invalid relative delay.")
    if strategy not in ("views", "interval") or type(count) is not int or count < 3:
        raise ValueError("Invalid selection strategy or image count.")
    values = load_calibration(calibration) if calibration else {}
    intrinsics = values.get("intrinsics")
    source_clock = False
    delay_source = "argument"
    if delay is None:
        delay = values.get("relative_delay_seconds")
        delay_source = "calibration" if delay is not None else "assumed_zero"
        source_clock = delay is not None and values.get("pose_clock") == "source"
        delay = delay or 0.0
    source = folder / "result.json"
    if not source.exists():
        source = folder / "plan.json"
    session = json.loads(source.read_text(encoding="utf-8"))
    output.mkdir(parents=True, exist_ok=False)
    result = {key: session.get(key) for key in ("synthetic", "landing_confirmed", "termination", "reference_completed")}
    try:
        center = session["settings"]["center_xz_m"]
        result.update(_tracking(folder, output, center))
        result["flight_metrics"] = flight_metrics(folder, rc_limit=session.get("rc_limit"), center_xz=center)
    except (OSError, KeyError, ValueError, ImportError) as error:
        result["tracking_error"] = repr(error)
    _select(folder, output, session, result, delay, strategy, intrinsics and intrinsics["fx"], count, source_clock)
    result.update(delay_source=delay_source, calibration_sha256=fingerprint(calibration) if calibration else None)
    if select_only:
        result["reconstruction"] = {"status": "not_requested"}
    elif result["usable_images"] < 3:
        result["reconstruction"] = {"status": "too_few_images"}
    else:
        try:
            metrics = offline_colmap.sparse(output / "images", output / "colmap", 1, intrinsics=intrinsics)
            result["reconstruction"] = dict(status="registered", **metrics)
        except (ImportError, OSError, RuntimeError, ValueError) as exc:
            result["reconstruction"] = {
                "status": "unavailable" if isinstance(exc, ImportError) else "failed",
                "error": repr(exc),
            }
    (output / "summary.json").write_text(json.dumps(result, indent=2, allow_nan=False), encoding="utf-8")
    return result


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("session", type=Path)
    parser.add_argument("output", type=Path)
    parser.add_argument("--delay", type=float,
                        help="Video minus pose latency in seconds. Default: measured value from --calibration, else 0.")
    parser.add_argument("--select-only", action="store_true")
    parser.add_argument("--strategy", choices=("views", "interval"), default="views",
                        help="views: improved selection; interval: evenly spaced baseline.")
    parser.add_argument("--count", type=int, default=72, help="Images for --strategy interval.")
    parser.add_argument("--calibration", type=Path, help="calibration.json with measured intrinsics.")
    args = parser.parse_args()
    print(json.dumps(analyze(args.session, args.output, delay=args.delay, select_only=args.select_only,
                             strategy=args.strategy, calibration=args.calibration, count=args.count), indent=2))


if __name__ == "__main__":
    main()

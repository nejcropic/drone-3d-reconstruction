"""Select observed views and attempt sparse reconstruction after a physical session."""

import argparse
import csv
import hashlib
import json
import math
import shutil
from itertools import pairwise
from pathlib import Path
from statistics import fmean

import cv2
import numpy as np

from drone_capture.analysis._trajectory_chart import write_trajectory
from drone_capture.capture.video_sync import PoseTimeline
from drone_capture.trajectory import _angle_delta
from scripts.reconstruction import offline_colmap
from scripts.reconstruction.synchronize_video import read_poses
from scripts.reconstruction.pose_timestamps import coalesce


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


def _timeline(folder):
    # Coalescing preserves invalid or ambiguous duplicate groups as barriers.
    samples = list(coalesce(read_poses(folder / "poses.csv")))
    return PoseTimeline(samples) if samples else None


def _select(folder, output, session, result, delay):
    center = session["settings"]["center_xz_m"]
    try:
        timeline = _timeline(folder)
    except (OSError, ValueError, TypeError, KeyError) as error:
        result["pose_error"] = str(error)
        timeline = None
    start, end = session.get("control_start", -math.inf), session.get("control_end", math.inf)
    frames = {}
    for row in _rows(folder / "frames.csv"):
        try:
            stamp = float(row["observed_monotonic_seconds"])
            if math.isfinite(stamp):
                frames[row["filename"]] = stamp
        except (KeyError, ValueError):
            continue
    times = sorted(frames.values())
    result["max_recorded_frame_gap_s"] = max((b - a for a, b in pairwise(times)), default=None)
    result["frames_during_control"] = sum(start <= t <= end for t in times) if "control_start" in session else None
    paths = sorted((folder / "frames").glob("*.jpg"))
    candidates, seen, best = [], set(), {}
    unreadable = duplicates = matched = 0
    for index, path in enumerate(paths):
        observed = frames.get(path.name)
        if observed is not None and not start <= observed <= end:
            continue
        try:
            data = path.read_bytes()
            image = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_GRAYSCALE) if data else None
        except (OSError, cv2.error):
            image = None
        if image is None:
            unreadable += 1
            continue
        digest = hashlib.sha256(data).digest()
        if digest in seen:
            duplicates += 1
            continue
        seen.add(digest)
        sharpness = float(cv2.Laplacian(image, cv2.CV_32F).var())
        match = timeline.match(observed, relative_delay_seconds=delay) if timeline and observed is not None else None
        angle = _angle(match.pose.position_m, center) if match else None
        if match:
            matched += 1
            key = ("angle", int(angle / 5))
        else:
            # Keep a time-ordered fallback even if the pose recorder or timestamp log failed.
            key = ("sequence", index * 36 // len(paths))
        item = {
            "filename": path.name,
            "observed_monotonic_seconds": observed,
            "sharpness": sharpness,
            "estimated_body_angle_deg": angle,
            "pose_matched": bool(match),
            "bracket_seconds": match.bracket_seconds if match else None,
            "selected": False,
        }
        candidates.append(item)
        if sharpness > 0 and (key not in best or sharpness > best[key]["sharpness"]):
            best[key] = item
    images = output / "images"
    images.mkdir()
    angles = []
    for item in best.values():
        item["selected"] = True
        shutil.copyfile(folder / "frames" / item["filename"], images / item["filename"])
        if item["pose_matched"]:
            angles.append(item["estimated_body_angle_deg"])
    with (output / "views.csv").open("x", encoding="utf-8", newline="") as stream:
        if candidates:
            writer = csv.DictWriter(stream, fieldnames=candidates[0])
            writer.writeheader()
            writer.writerows(candidates)
    angles.sort()
    coverage = None
    if angles:
        coverage = 360 - max(b - a for a, b in zip(angles, [*angles[1:], angles[0] + 360]))
    result.update(
        recording_available=bool(paths),
        unreadable_frames=unreadable,
        exact_duplicates=duplicates,
        distinct_frames=len(candidates),
        pose_matches=matched,
        usable_images=len(best),
        selected_without_pose=len(best) - len(angles),
        angular_coverage_deg=coverage,
        synchronization="estimated rigid-body pose at host observation minus assumed delay",
        assumed_delay_seconds=delay,
    )


def analyze(folder, output, *, delay=0.0, select_only=False):
    if not math.isfinite(delay):
        raise ValueError("Invalid relative delay.")
    source = folder / "result.json"
    if not source.exists():
        source = folder / "plan.json"
    session = json.loads(source.read_text(encoding="utf-8"))
    output.mkdir(parents=True, exist_ok=False)
    result = {key: session.get(key) for key in ("synthetic", "landing_confirmed", "termination", "reference_completed")}
    try:
        result.update(_tracking(folder, output, session["settings"]["center_xz_m"]))
    except (OSError, KeyError, ValueError, ImportError) as error:
        result["tracking_error"] = repr(error)
    _select(folder, output, session, result, delay)
    if select_only:
        result["reconstruction"] = {"status": "not_requested"}
    elif result["usable_images"] < 3:
        result["reconstruction"] = {"status": "too_few_images"}
    else:
        try:
            metrics = offline_colmap.sparse(output / "images", output / "colmap", 1)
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
    parser.add_argument("--delay", type=float, default=0.0, help="Assumed video minus pose latency in seconds.")
    parser.add_argument("--select-only", action="store_true")
    args = parser.parse_args()
    print(json.dumps(analyze(args.session, args.output, delay=args.delay, select_only=args.select_only), indent=2))


if __name__ == "__main__":
    main()

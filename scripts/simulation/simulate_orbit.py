"""Offline orbit, tracking and synthetic capture export; no hardware interfaces."""

import csv
from datetime import datetime
import json
import math
from pathlib import Path

from PIL import Image, ImageDraw

from drone_capture.flight.optitrack_hold import _continuous, _read_pose
from drone_capture.config import load_trajectory_config
from drone_capture.trajectory import TimedTrajectory, _angle_delta, plan_capture_trajectory
from scripts.simulation.evaluate_tracking import simulate
from scripts.simulation.adaptive_progress import AdaptiveProgress

ROOT = Path(__file__).resolve().parents[2]
FLIGHT_FIELDS = ("elapsed", "tracking_valid", "pose_age", "x", "y", "z", "yaw",
                 "x_ref", "y_ref", "z_ref", "yaw_ref", "frame_number", "sample_time_s",
                 "qx", "qy", "qz", "qw", "rc_lr", "rc_fb", "rc_ud", "rc_yaw", "trajectory_time_s", "speed_scale")
CAPTURE_FIELDS = ("view_index", "planned_time_s", "circle_elapsed_s", "filename",
                  "write_success", "accepted", "reason", "sample_time_s", "frame_number",
                  "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw", "synthetic")


def _placeholder(path, index, timestamp):
    image = Image.new("RGB", (320, 240), "#253044")
    label = f"SYNTHETIC / NOT CAMERA DATA\nView {index}\nPose time {timestamp:.3f} s"
    ImageDraw.Draw(image).multiline_text((20, 85), label, fill="white")
    image.save(path)


def run_orbit(points, output: Path, *, speed_m_s=0.024, yaw_rate_deg_s=5,
              ramp_seconds=1, window_s=0.25, position_tolerance_m=0.02,
              yaw_tolerance_deg=3, seed=0, dropout=1, limit=20,
              horizontal_gain=1.0, yaw_gain=1.0, delay_ticks=2, adaptive=False):
    """Export simulated observations and one result per planned capture point."""
    points = tuple(points)
    if not all(math.isfinite(v) and v > 0 for v in (window_s, position_tolerance_m, yaw_tolerance_deg)):
        raise ValueError("Capture tolerances must be finite and positive.")
    trajectory = TimedTrajectory(points, speed_m_s=speed_m_s,
                                 yaw_rate_deg_s=yaw_rate_deg_s, ramp_seconds=ramp_seconds)
    views = [(t, p) for t, p in zip(trajectory.waypoint_times, points) if p.capture]
    if not views:
        raise ValueError("No capture points.")
    output = Path(output)
    output.mkdir(parents=True, exist_ok=False)
    (output / "images").mkdir()
    progress = AdaptiveProgress() if adaptive else None
    next_view = 0
    ticks = saturated = 0
    saved = 0
    last_time = None
    last_pose = None
    # First observation is accepted; after a gap, require three distinct fresh poses.
    consecutive = 3
    recovering = False
    outcome = "aborted"
    error = None
    result = None
    with (output / "flight.csv").open("x", newline="", encoding="utf-8") as flight_file, \
            (output / "capture_metadata.csv").open("x", newline="", encoding="utf-8") as capture_file:
        flight = csv.DictWriter(flight_file, fieldnames=FLIGHT_FIELDS)
        captures = csv.DictWriter(capture_file, fieldnames=CAPTURE_FIELDS)
        flight.writeheader()
        captures.writeheader()

        def finish_view(now, *, pose=None, measurement=None, reason=""):
            nonlocal next_view, saved
            planned_time, _ = views[next_view]
            index = next_view + 1
            row = dict(view_index=index, planned_time_s=planned_time, circle_elapsed_s=now,
                       filename="", write_success=False, accepted=False, reason=reason, synthetic=True)
            if pose is not None:
                filename = f"images/view_{index:04d}.png"
                try:
                    _placeholder(output / filename, index, measurement.source_timestamp_seconds)
                except OSError as exc:
                    row["reason"] = f"write_failed: {exc}"
                    captures.writerow(row)
                    next_view += 1
                    raise
                row.update(filename=filename, write_success=True, accepted=True,
                           sample_time_s=measurement.source_timestamp_seconds,
                           frame_number=pose.frame)
                row.update(zip(("x_m", "y_m", "z_m"), pose.position))
                row.update(zip(("qx", "qy", "qz", "qw"), measurement.quaternion_xyzw))
                saved += 1
            captures.writerow(row)
            next_view += 1

        def observe(now, reference, snapshot, command):
            nonlocal last_time, last_pose, consecutive, recovering, ticks, saturated
            ticks += 1
            saturated += max(map(abs, command.channels)) >= limit
            pose = _read_pose(snapshot, now)
            fresh = pose is not None
            if pose is None:
                consecutive = 0
                recovering = True
            elif last_pose is not None and pose == last_pose:
                # Repeated poses must not advance recovery or trigger capture.
                fresh = False
            elif last_pose is not None and (not _continuous(last_pose, pose)
                    or pose.stream != last_pose.stream or pose.frame <= last_pose.frame
                    or pose.received <= last_pose.received):
                consecutive = 0
                recovering = True
                pose = None
                fresh = False
            else:
                consecutive += 1
                if consecutive >= 3:
                    recovering = False
                last_pose = pose
            measurement = snapshot.measurement
            phase = now if progress is None else progress.phase
            row = dict(elapsed=now, trajectory_time_s=phase,
                       speed_scale=1.0 if progress is None else progress.scale,
                       tracking_valid=pose is not None,
                       x_ref=reference.position[0], y_ref=reference.position[1],
                       z_ref=reference.position[2], yaw_ref=reference.yaw_deg)
            row.update(zip(("rc_lr", "rc_fb", "rc_ud", "rc_yaw"), command.channels))
            if pose is not None:
                row.update(pose_age=now - pose.received, yaw=pose.yaw, frame_number=pose.frame,
                           sample_time_s=measurement.source_timestamp_seconds)
                row.update(zip(("x", "y", "z"), pose.position))
                row.update(zip(("qx", "qy", "qz", "qw"), measurement.quaternion_xyzw))
            flight.writerow(row)
            last_time = now
            while next_view < len(views):
                planned_time, point = views[next_view]
                if phase > planned_time + window_s:
                    finish_view(now, reason="capture_window_expired")
                    continue
                if phase < planned_time - window_s or not fresh or recovering:
                    break
                if (math.dist(pose.position, (point.x_m, point.y_m, point.z_m)) > position_tolerance_m
                        or abs(_angle_delta(point.yaw_deg, pose.yaw)) > yaw_tolerance_deg):
                    break
                finish_view(now, pose=pose, measurement=measurement)
                # At most one capture per observation, even for overlapping windows.
                break

        try:
            result = simulate(trajectory, feedforward=True, seed=seed, dropout=dropout, observer=observe,
                              limit=limit, horizontal_gain=horizontal_gain, yaw_gain=yaw_gain, delay_ticks=delay_ticks,
                              **({"progress": progress} if adaptive else {}))
            outcome = "completed" if result.completed and saved == len(views) else "incomplete"
        except TimeoutError as exc:
            error = str(exc)
        except OSError as exc:
            error = str(exc)
            raise
        finally:
            if last_time is not None:
                while next_view < len(views):
                    finish_view(last_time, reason="simulation_aborted" if outcome == "aborted" else "not_captured")
            finished_at = progress.finished_at if progress is not None else trajectory.duration
            if last_time is None or (finished_at is not None and last_time < finished_at):
                finished_at = None
            summary = dict(synthetic=True, outcome=outcome, planned_views=len(views), saved_views=saved,
                           path_duration_s=trajectory.duration, error=error, adaptive=adaptive,
                           actual_duration_s=finished_at,
                           elapsed_s=last_time,
                           tracking_rmse_mm=result.rmse_mm if result else None,
                           tracking_yaw_rmse_deg=result.yaw_rmse_deg if result else None,
                           tracking_peak_mm=result.peak_mm if result else None,
                           tail_peak_mm=result.tail_peak_mm if result else None,
                           settled=result.completed if result else False,
                           rc_limit_fraction=saturated / ticks if ticks else None)
            (output / "result.json").write_text(json.dumps(summary, indent=2) + "\n", encoding="utf-8")
    return summary


def main():
    points = plan_capture_trajectory(**load_trajectory_config(ROOT / "config.yaml"))
    output = ROOT / "data/simulated_orbits" / f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
    result = run_orbit(points, output)
    print(output)
    print(json.dumps(result, indent=2))
    if result["outcome"] != "completed":
        raise SystemExit(1)


if __name__ == "__main__":
    main()

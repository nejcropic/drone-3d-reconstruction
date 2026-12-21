"""Align recorded image observation times to raw OptiTrack poses offline."""

import argparse
import csv
import math
from pathlib import Path
from statistics import median

from drone_capture.capture.video_sync import PoseTimeline, camera_pose
from drone_capture.models import OptiTrackMeasurement
from scripts.reconstruction.pose_timestamps import coalesce


def read_poses(path):
    def number(value):
        return float(value) if value else None

    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            yield OptiTrackMeasurement(
                int(row["rigid_body_id"]), int(row["frame_number"]),
                *(number(row[k]) for k in ("x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")),
                row["tracking_valid"] == "1", row["reported_tracking_valid"] == "1",
                number(row["source_timestamp_seconds"]), float(row["received_monotonic_seconds"]),
                int(row["session_generation"]), row.get("invalid_reason") or None,
            )


def pose_timeline(path, *, source_clock=True):
    """Pose timeline and its clock: the smooth source clock, or receive times without source stamps."""
    samples = list(read_poses(path))
    if source_clock and samples and all(m.source_timestamp_seconds is not None for m in samples):
        offset = median(m.received_monotonic_seconds - m.source_timestamp_seconds for m in samples)
        return PoseTimeline(samples, source_to_host_offset_seconds=offset), "source"
    # Coalescing preserves invalid or ambiguous duplicate groups as barriers.
    return PoseTimeline(list(coalesce(samples))), "receive"


def synchronize(pose_csv, frame_csv, output_csv, *, relative_delay_seconds, source_clock=False,
                max_gap_seconds=0.05, translation_body_m=None, quaternion_body_from_camera_xyzw=None,
                coalesce_receive_times=False):
    if not math.isfinite(relative_delay_seconds):
        raise ValueError("Relative delay must be finite.")
    if (translation_body_m is None) != (quaternion_body_from_camera_xyzw is None):
        raise ValueError("Provide both camera extrinsics or neither.")
    samples = list(read_poses(pose_csv))
    if coalesce_receive_times:
        if source_clock:
            raise ValueError("Receive-time coalescing cannot be combined with source-clock alignment.")
        samples = list(coalesce(samples))
    offset = None
    if source_clock:
        if not samples or any(m.source_timestamp_seconds is None for m in samples):
            raise ValueError("Missing source timestamps.")
        offset = median(m.received_monotonic_seconds - m.source_timestamp_seconds for m in samples)
    timeline = PoseTimeline(samples, max_gap_seconds=max_gap_seconds, source_to_host_offset_seconds=offset)
    fields = ("filename", "observed_monotonic_seconds", "target_pose_time", "relative_delay_seconds",
              "source_to_host_offset_seconds", "pose_matched", "before_frame", "after_frame", "bracket_seconds",
              "pose_frame", "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw")
    count = matched = 0
    with Path(frame_csv).open(encoding="utf-8-sig", newline="") as source, \
            Path(output_csv).open("x", encoding="utf-8", newline="") as output:
        writer = csv.DictWriter(output, fieldnames=fields)
        writer.writeheader()
        for frame in csv.DictReader(source):
            observed = float(frame["observed_monotonic_seconds"])
            result = timeline.match(observed, relative_delay_seconds=relative_delay_seconds)
            row = dict(filename=frame["filename"], observed_monotonic_seconds=observed,
                       target_pose_time=observed - relative_delay_seconds,
                       relative_delay_seconds=relative_delay_seconds, source_to_host_offset_seconds=offset,
                       pose_matched=result is not None)
            if result is not None:
                pose = result.pose
                frame_name = "rigid_body"
                if translation_body_m is not None:
                    pose = camera_pose(pose, translation_body_m=translation_body_m,
                                       quaternion_body_from_camera_xyzw=quaternion_body_from_camera_xyzw)
                    frame_name = "camera"
                row.update(before_frame=result.before_frame, after_frame=result.after_frame,
                           bracket_seconds=result.bracket_seconds, pose_frame=frame_name)
                row.update(zip(("x_m", "y_m", "z_m"), pose.position_m))
                row.update(zip(("qx", "qy", "qz", "qw"), pose.quaternion_xyzw))
                matched += 1
            writer.writerow(row)
            count += 1
    return count, matched, offset


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("pose_csv", type=Path)
    parser.add_argument("frame_csv", type=Path)
    parser.add_argument("output_csv", type=Path)
    parser.add_argument("--relative-delay-seconds", type=float, required=True)
    parser.add_argument("--coalesce-receive-times", action="store_true")
    parser.add_argument("--source-clock", action="store_true", help="Map source time by median receive-source offset.")
    parser.add_argument("--max-gap-seconds", type=float, default=0.05)
    parser.add_argument("--translation-body-m", type=float, nargs=3)
    parser.add_argument("--quaternion-body-from-camera-xyzw", type=float, nargs=4)
    args = parser.parse_args()
    count, matched, offset = synchronize(**vars(args))
    print(f"Estimated pose matches: {matched}/{count}; source-to-host offset: {offset}")
    print("Matches are estimates, not evidence of exposure-time synchronization.")


if __name__ == "__main__":
    main()

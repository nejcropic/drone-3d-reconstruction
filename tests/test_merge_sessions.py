"""Flights of one object joined into one session keep every image with its own pose."""

import csv
import json

import pytest

from drone_capture.analysis.flight_metrics import flight_metrics
from scripts.reconstruction.merge_sessions import merge
from scripts.reconstruction.synchronize_video import pose_timeline


def write(path, rows):
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(rows[0]))
        writer.writeheader()
        writer.writerows(rows)


def flight(folder, *, clock, source, x, height, center=(0.0, 0.0)):
    """Two seconds under control. The host clock was restarted between the flights."""
    (folder / "frames").mkdir(parents=True)
    frames = [{"sequence": i, "filename": f"{i:08}.jpg", "observed_monotonic_seconds": clock + i / 10} for i in range(30)]
    for row in frames:
        (folder / "frames" / row["filename"]).write_bytes(f"{x}-{row['sequence']}".encode())
    write(folder / "frames.csv", frames)
    write(folder / "poses.csv", [
        dict(rigid_body_id=15, frame_number=i, session_generation=3, x_m=x + i / 1000, y_m=height, z_m=0, qx=0, qy=0, qz=0,
             qw=1, tracking_valid=1, reported_tracking_valid=1, invalid_reason="", sample_state="valid", age_seconds=0,
             source_timestamp_seconds=source + i / 100, received_monotonic_seconds=clock + i / 100) for i in range(300)])
    write(folder / "flight.csv", [
        dict(time=clock + 0.5 + i / 20, elapsed=9 + i / 20, phase="orbit", tracking_valid=True, pose_age=0, x=x, y=height,
             z=0, x_ref=0, y_ref=height, z_ref=0, position_error_m=x, yaw_error_deg=1, battery_percent=90 - i // 20)
        for i in range(41)])
    write(folder / "rc.csv", [dict(started=clock + 0.5, completed=clock + 0.5, status="completed", lr=0, fb=0, ud=0, yaw=0)])
    (folder / "result.json").write_text(json.dumps(dict(
        body=15, synthetic=False, control_start=clock + 0.5, control_end=clock + 2.5, landing_confirmed=True,
        reference_completed=True, termination="completed", rc_limit=20,
        settings=dict(center_xz_m=list(center), radius_m=0.6, nose_axis="-Z", object_radius_m=0.1, height_y_m=height - 1),
        flight_settings=dict(height_y_m=height))))
    return folder


def test_every_image_keeps_its_pose_and_metrics_cover_both_flights(tmp_path):
    low = flight(tmp_path / "low", clock=5000, source=100, x=0.01, height=1.7)
    high = flight(tmp_path / "high", clock=40, source=900, x=0.03, height=2.0)
    info = merge([low, high], tmp_path / "both")
    assert info == {"images": 42, "poses": 502, "heights_y_m": [0.7, 1.0]}

    timeline, clock = pose_timeline(tmp_path / "both/poses.csv")
    assert clock == "source"
    with (tmp_path / "both/frames.csv").open(newline="") as stream:
        rows = list(csv.DictReader(stream))
    for row in rows:
        flown, sequence = row["filename"][:2], int(row["sequence"])
        pose = timeline.match(float(row["observed_monotonic_seconds"]), relative_delay_seconds=0.1).pose
        x, height = (0.01, 1.7) if flown == "01" else (0.03, 2.0)
        assert pose.position_m == pytest.approx((x + (sequence - 1) / 100, height, 0), abs=1e-6)
        assert (tmp_path / "both/frames" / row["filename"]).read_bytes() == f"{x}-{sequence}".encode()

    metrics = flight_metrics(tmp_path / "both", center_xz=(0, 0))
    assert metrics["controlled_duration_s"] == pytest.approx(4.0)
    assert metrics["position_error_m"]["rmse"] == pytest.approx(((0.01 ** 2 + 0.03 ** 2) / 2) ** 0.5)


def test_flights_of_different_setups_or_without_control_are_rejected(tmp_path):
    first = flight(tmp_path / "a", clock=10, source=1, x=0, height=1.7)
    moved = flight(tmp_path / "b", clock=10, source=1, x=0, height=1.7, center=(0.1, 0))
    with pytest.raises(ValueError, match="another body, object or circle"):
        merge([first, moved], tmp_path / "out")
    result = json.loads((moved / "result.json").read_text())
    del result["control_start"]
    (moved / "result.json").write_text(json.dumps(result))
    with pytest.raises(ValueError, match="no recorded closed-loop"):
        merge([first, moved], tmp_path / "out")
    with pytest.raises(ValueError, match="two different"):
        merge([first, first], tmp_path / "out")
    assert not (tmp_path / "out").exists()

"""Incremental CSV and JSON storage for passive OptiTrack sessions."""

from contextlib import contextmanager
import csv
import json
from pathlib import Path


OPTITRACK_FIELDS = [
    "rigid_body_id", "frame_number", "session_generation",
    "x_m", "y_m", "z_m", "qx", "qy", "qz", "qw",
    "tracking_valid", "reported_tracking_valid", "invalid_reason",
    "sample_state", "age_seconds", "source_timestamp_seconds",
    "received_monotonic_seconds",
]


def optitrack_measurement_row(measurement, snapshot=None):
    return {
        "rigid_body_id": measurement.rigid_body_id,
        "frame_number": measurement.frame_number,
        "session_generation": measurement.session_generation,
        "x_m": measurement.x_m, "y_m": measurement.y_m, "z_m": measurement.z_m,
        "qx": measurement.qx, "qy": measurement.qy, "qz": measurement.qz, "qw": measurement.qw,
        "tracking_valid": int(measurement.tracking_valid),
        "reported_tracking_valid": int(measurement.reported_tracking_valid),
        "invalid_reason": measurement.invalid_reason or "",
        "sample_state": snapshot.state.value if snapshot is not None else "",
        "age_seconds": (f"{snapshot.age_seconds:.9f}"
                        if snapshot is not None and snapshot.age_seconds is not None else ""),
        "source_timestamp_seconds": measurement.source_timestamp_seconds,
        "received_monotonic_seconds": f"{measurement.received_monotonic_seconds:.9f}",
    }


def append_optitrack_measurement(writer, stream, measurement, snapshot=None) -> None:
    writer.writerow(optitrack_measurement_row(measurement, snapshot))
    stream.flush()


@contextmanager
def open_optitrack_csv(path: Path):
    """Create a new CSV and flush every sample so interrupted sessions persist."""
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=OPTITRACK_FIELDS)
        writer.writeheader()
        stream.flush()
        try:
            yield writer, stream
        finally:
            stream.flush()


def write_optitrack_metadata(path: Path, metadata: dict) -> None:
    path = Path(path)
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8") as stream:
        json.dump(metadata, stream, indent=2, ensure_ascii=False, default=repr)
        stream.write("\n")
        stream.flush()

"""Capture a serial photo series without taking off or changing protocols."""

from dataclasses import dataclass
from datetime import datetime
import csv
import math
from pathlib import Path
import time


@dataclass(frozen=True)
class CaptureResult:
    quality: str
    filename: str
    requested_at: str
    elapsed_seconds: float
    transfer_seconds: float
    width: int
    height: int
    size_bytes: int


def capture_series(drone, output_dir: Path, *, qualities=("high", "low"), count=10,
                   interval_seconds=1.0, timeout_seconds=30.0) -> list[CaptureResult]:
    """Capture each requested quality serially, preserving original JPEG bytes.

    ``transfer_seconds`` is the driver's request-to-complete duration; exposure
    time is not available from this camera. The passed driver must already be open.
    """
    if type(count) is not int or count < 1:
        raise ValueError("Število fotografij mora biti pozitivno celo število.")
    if type(interval_seconds) not in (int, float) or not math.isfinite(interval_seconds) or interval_seconds < 0:
        raise ValueError("Premor med fotografijami mora biti končno nenegativno število.")
    if type(timeout_seconds) not in (int, float) or not math.isfinite(timeout_seconds) or timeout_seconds <= 0:
        raise ValueError("Timeout mora biti pozitivno končno število.")
    quality_list = tuple(qualities)
    if not quality_list or any(q not in ("high", "low") for q in quality_list):
        raise ValueError("Kakovosti morajo biti 'high' ali 'low'.")

    output_dir.mkdir(parents=True, exist_ok=False)
    metadata_path = output_dir / "capture_metadata.csv"
    fields = ["filename", "requested_quality", "requested_at", "elapsed_seconds",
              "transfer_seconds", "width", "height", "bytes"]
    results = []
    for quality in quality_list:
        drone.set_photo_quality(quality)
        for index in range(count):
            requested_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
            started = time.monotonic()
            photo = drone.take_photo(timeout=timeout_seconds)
            elapsed = time.monotonic() - started
            filename = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{quality}_{index + 1:02d}.jpg"
            (output_dir / filename).write_bytes(photo.jpeg)
            result = CaptureResult(quality, filename, requested_at, elapsed,
                                   photo.transfer_seconds, photo.width, photo.height,
                                   len(photo.jpeg))
            row = {"filename": result.filename, "requested_quality": quality,
                   "requested_at": requested_at, "elapsed_seconds": f"{elapsed:.6f}",
                   "transfer_seconds": f"{photo.transfer_seconds:.6f}",
                   "width": photo.width, "height": photo.height, "bytes": len(photo.jpeg)}
            needs_header = not metadata_path.exists() or metadata_path.stat().st_size == 0
            with metadata_path.open("a", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=fields)
                if needs_header:
                    writer.writeheader()
                writer.writerow(row)
            results.append(result)
            print(f"{quality} {index + 1}/{count}: {photo.width} x {photo.height}, "
                  f"{len(photo.jpeg):,} B, {photo.transfer_seconds:.2f} s -> {filename}", flush=True)
            if interval_seconds and index + 1 < count:
                time.sleep(interval_seconds)
    return results

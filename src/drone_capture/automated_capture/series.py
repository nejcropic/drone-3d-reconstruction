"""Capture a serial photo or video-frame series with one protocol per session."""

from contextlib import nullcontext
from dataclasses import dataclass
from datetime import datetime
import csv
import math
from pathlib import Path
import time

import numpy as np
from PIL import Image


FRAME_TIMEOUT_SECONDS = 30.0
PLACEHOLDER_SHAPE = (300, 400, 3)
CSV_FIELDS = ["capture_mode", "requested_photo_quality", "filename", "width", "height",
              "bytes", "requested_at", "capture_duration_seconds", "duration_basis"]


@dataclass(frozen=True)
class CaptureResult:
    mode: str
    requested_photo_quality: str
    filename: str
    requested_at: str
    capture_duration_seconds: float
    duration_basis: str
    width: int
    height: int
    size_bytes: int


def _valid_frame(frame) -> bool:
    return (frame is not None and getattr(frame, "ndim", 0) == 3
            and frame.shape[2] >= 3 and frame.size > 0
            and tuple(frame.shape) != PLACEHOLDER_SHAPE)


def _next_frame(reader, deadline):
    while time.monotonic() < deadline:
        frame = reader.frame
        if _valid_frame(frame):
            return frame
        time.sleep(0.02)
    raise TimeoutError("Video v nastavljenem roku ni dal veljavne sličice.")


def _write_row(path: Path, row: dict) -> None:
    needs_header = not path.exists() or path.stat().st_size == 0
    with path.open("a", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=CSV_FIELDS)
        if needs_header:
            writer.writeheader()
        writer.writerow(row)


def capture_series(drone, output_dir: Path, *, mode="photo", photo_quality="low", count=10,
                   interval_seconds=1.0, timeout_seconds=FRAME_TIMEOUT_SECONDS) -> list[CaptureResult]:
    """Capture one mode only, preserving native JPEGs or full-resolution PNG frames.

    The caller must provide an unopened public ``TelloDriver``. ``photo`` uses
    its native-photo protocol; ``video_frame`` uses its SDK camera protocol.
    Switching between them requires closing the session and power-cycling Tello.
    """
    if mode not in ("photo", "video_frame"):
        raise ValueError("Način zajema mora biti 'photo' ali 'video_frame'.")
    if photo_quality not in ("high", "low"):
        raise ValueError("JPEG kakovost mora biti 'high' ali 'low'.")
    if type(count) is not int or count < 1:
        raise ValueError("Število fotografij mora biti pozitivno celo število.")
    if type(interval_seconds) not in (int, float) or not math.isfinite(interval_seconds) or interval_seconds < 0:
        raise ValueError("Premor med fotografijami mora biti končno nenegativno število.")
    if (type(timeout_seconds) not in (int, float) or not math.isfinite(timeout_seconds)
            or timeout_seconds <= 0):
        raise ValueError("Timeout zajema mora biti pozitivno končno število.")

    output_dir.mkdir(parents=True, exist_ok=False)
    metadata_path = output_dir / "capture_metadata.csv"
    results = []
    camera = drone.camera() if mode == "video_frame" else nullcontext(None)
    with camera as reader:
        if mode == "photo":
            # The driver's configured quality is applied when its photo adapter
            # opens. Avoid sending the same native setting twice.
            if drone.photo_quality != photo_quality:
                drone.set_photo_quality(photo_quality)
        for index in range(count):
            requested_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
            started = time.monotonic()
            if mode == "photo":
                photo = drone.take_photo(timeout=timeout_seconds)
                payload = photo.jpeg
                width, height = photo.width, photo.height
                duration = photo.transfer_seconds
                basis = "ukaz-do-prejema-JPEG"
                suffix = "jpg"
            else:
                frame = _next_frame(reader, started + timeout_seconds)
                pixels = np.asarray(frame[:, :, :3]).copy()
                duration = time.monotonic() - started
                height, width = pixels.shape[:2]
                from io import BytesIO

                buffer = BytesIO()
                Image.fromarray(pixels, mode="RGB").save(buffer, format="PNG")
                payload = buffer.getvalue()
                basis = "zahteva-do-branja-slicice"
                suffix = "png"

            filename = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{mode}_{index + 1:03d}.{suffix}"
            (output_dir / filename).write_bytes(payload)
            requested_quality = photo_quality if mode == "photo" else "not_applicable"
            result = CaptureResult(mode, requested_quality, filename, requested_at, duration,
                                   basis, width, height, len(payload))
            row = {"capture_mode": mode, "requested_photo_quality": requested_quality,
                   "filename": filename, "width": width, "height": height,
                   "bytes": len(payload), "requested_at": requested_at,
                   "capture_duration_seconds": f"{duration:.6f}", "duration_basis": basis}
            _write_row(metadata_path, row)
            results.append(result)
            print(f"{mode} {index + 1}/{count}: {width} x {height}, {len(payload):,} B, "
                  f"{duration:.2f} s -> {filename}", flush=True)
            if interval_seconds and index + 1 < count:
                time.sleep(interval_seconds)
    return results

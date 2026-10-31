"""Serial photo or video-frame capture with one protocol per session."""

from contextlib import nullcontext
from datetime import datetime
from pathlib import Path
import time

import numpy as np

from ..models import CaptureMetadata, CaptureResult
from ..storage import append_capture_metadata, encode_png_rgb, save_image_bytes
from ..validation import (validate_capture_count, validate_capture_interval, validate_capture_mode,
                          validate_capture_timeout, validate_photo_quality)

FRAME_TIMEOUT_SECONDS = 30.0
PLACEHOLDER_SHAPE = (300, 400, 3)


def _valid_frame(frame) -> bool:
    return (frame is not None and getattr(frame, "ndim", 0) == 3
            and frame.shape[2] >= 3 and frame.size > 0
            and tuple(frame.shape) != PLACEHOLDER_SHAPE)


def _wait_for_frame(reader, deadline):
    while time.monotonic() < deadline:
        frame = reader.frame
        if _valid_frame(frame):
            return frame
        time.sleep(0.02)
    raise TimeoutError("Video v nastavljenem roku ni dal veljavne sličice.")


def capture_series(drone, output_dir: Path, *, mode="photo", photo_quality="low", count=10,
                   interval_seconds=1.0, timeout_seconds=FRAME_TIMEOUT_SECONDS) -> list[CaptureResult]:
    """Capture one configured mode; save JPEG bytes unchanged or source RGB as PNG.

    ``drone`` is an unopened public ``TelloDriver``. Photo uses its native
    protocol; video_frame uses its SDK camera protocol. Switching modes requires
    a new process/session and a Tello power cycle.
    """
    validate_capture_mode(mode)
    validate_photo_quality(photo_quality)
    validate_capture_count(count)
    validate_capture_interval(interval_seconds)
    validate_capture_timeout(timeout_seconds)

    output_dir.mkdir(parents=True, exist_ok=False)
    metadata_path = output_dir / "capture_metadata.csv"
    results = []
    camera = drone.camera() if mode == "video_frame" else nullcontext(None)
    with camera as reader:
        if mode == "photo" and drone.photo_quality != photo_quality:
            drone.set_photo_quality(photo_quality)
        for index in range(count):
            requested_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
            started = time.monotonic()
            if mode == "photo":
                photo = drone.take_photo(timeout=timeout_seconds)
                payload = photo.jpeg
                width, height = photo.width, photo.height
                duration = photo.transfer_seconds
                duration_basis = "ukaz-do-prejema-JPEG"
                extension = "jpg"
            else:
                frame = _wait_for_frame(reader, started + timeout_seconds)
                pixels = np.asarray(frame[:, :, :3]).copy()
                duration = time.monotonic() - started
                height, width = pixels.shape[:2]
                payload = encode_png_rgb(pixels)
                duration_basis = "zahteva-do-branja-slicice"
                extension = "png"

            filename = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{mode}_{index + 1:03d}.{extension}"
            save_image_bytes(output_dir / filename, payload)
            requested_quality = photo_quality if mode == "photo" else "not_applicable"
            record = CaptureMetadata(
                mode=mode, photo_quality=requested_quality, filename=filename,
                width=width, height=height, byte_size=len(payload), requested_at=requested_at,
                duration_seconds=duration, duration_basis=duration_basis,
            )
            append_capture_metadata(metadata_path, record)
            results.append(CaptureResult(
                mode=mode, requested_photo_quality=requested_quality,
                filename=filename, requested_at=requested_at,
                capture_duration_seconds=duration, duration_basis=duration_basis,
                width=width, height=height, size_bytes=len(payload),
            ))
            if interval_seconds and index + 1 < count:
                time.sleep(interval_seconds)
    return results

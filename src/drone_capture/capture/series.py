"""Serial photo or video-frame capture with one protocol per session."""

from concurrent.futures import ThreadPoolExecutor
from contextlib import nullcontext
from dataclasses import replace
from datetime import datetime
from pathlib import Path
from threading import Event
import time

import numpy as np

from ..models import CaptureMetadata, CaptureResult
from ..storage import append_capture_metadata, encode_png_rgb, save_image_bytes
from ..validation import (validate_capture_count, validate_capture_interval, validate_capture_mode,
                          validate_capture_timeout, validate_photo_quality, validate_video_readiness)

FRAME_TIMEOUT_SECONDS = 30.0
PLACEHOLDER_SHAPE = (300, 400, 3)


def _valid_frame(frame) -> bool:
    return (frame is not None and getattr(frame, "ndim", 0) == 3
            and frame.shape[2] >= 3 and frame.size > 0
            and tuple(frame.shape) != PLACEHOLDER_SHAPE)


def _wait_for_new_frame(reader, previous_frame, deadline):
    while True:
        frame = reader.frame
        if frame is not previous_frame and _valid_frame(frame):
            return frame
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError("Video v časovni omejitvi ni dal nove dekodirane sličice veljavne velikosti.")
        time.sleep(min(0.02, remaining))


def _wait_for_video_ready(reader, *, warmup_seconds, readiness_timeout_seconds):
    started = time.monotonic()
    deadline = started + readiness_timeout_seconds
    previous_frame = reader.frame
    first_valid_at = None
    latest_frame = previous_frame
    while True:
        frame = reader.frame
        now = time.monotonic()
        if frame is not latest_frame:
            latest_frame = frame
            if _valid_frame(frame):
                if first_valid_at is None:
                    first_valid_at = now
                if now - first_valid_at >= warmup_seconds:
                    return frame, now - started
        remaining = deadline - now
        if remaining <= 0:
            raise TimeoutError(
                "Video tok v časovni omejitvi ni postal pripravljen: ni bilo dovolj novih "
                "dekodiranih sličic veljavne velikosti za ogrevanje."
            )
        time.sleep(min(0.02, remaining))


def capture_series(drone, output_dir: Path, *, mode="photo", photo_quality="low", count=10,
                   interval_seconds=1.0, timeout_seconds=FRAME_TIMEOUT_SECONDS,
                   warmup_seconds=2.0, readiness_timeout_seconds=20.0,
                   stop_event: Event | None = None, write_mode="inline",
                   post_transfer_delay_seconds=0.0) -> list[CaptureResult]:
    """Capture one configured mode; save JPEG bytes unchanged or source RGB as PNG.

    ``drone`` is an unopened public ``TelloDriver``. Photo uses its native
    protocol; video_frame uses its SDK camera protocol. Switching modes requires
    a new process/session and a Tello power cycle.

    interval_seconds is the minimum spacing between request starts, not an
    extra delay after transfer. Slow requests never cause catch-up bursts.
    stop_event stops between requests; an in-flight transfer finishes first.
    """
    if write_mode not in ("inline", "background"):
        raise ValueError("write_mode mora biti inline ali background.")
    validate_capture_mode(mode)
    validate_photo_quality(photo_quality)
    validate_capture_count(count)
    validate_capture_interval(interval_seconds)
    validate_capture_interval(post_transfer_delay_seconds)
    validate_capture_timeout(timeout_seconds)
    if mode == "video_frame":
        validate_video_readiness(warmup_seconds, readiness_timeout_seconds)

    output_dir.mkdir(parents=True, exist_ok=False)
    metadata_path = output_dir / "capture_metadata.csv"
    results = []
    warmup_duration = None
    series_capture_started = None
    series_capture_duration = None
    last_video_frame = None
    camera = drone.camera() if mode == "video_frame" else nullcontext(None)
    pending_write = None
    with camera as reader, ThreadPoolExecutor(max_workers=1) as writer:
        if mode == "video_frame":
            last_video_frame, warmup_duration = _wait_for_video_ready(
                reader, warmup_seconds=warmup_seconds,
                readiness_timeout_seconds=readiness_timeout_seconds,
            )
        if mode == "photo" and drone.photo_quality != photo_quality:
            drone.set_photo_quality(photo_quality)
        series_capture_started = time.monotonic()
        previous_request_started = None
        previous_photo_completed = None
        for index in range(count):
            if stop_event is not None and stop_event.is_set():
                break
            if previous_request_started is not None:
                deadline = previous_request_started + interval_seconds
                if mode == "photo":
                    deadline = max(deadline, previous_photo_completed + post_transfer_delay_seconds)
                remaining = deadline - time.monotonic()
                if remaining > 0:
                    if stop_event is not None:
                        if stop_event.wait(remaining):
                            break
                    else:
                        time.sleep(remaining)
            if stop_event is not None and stop_event.is_set():
                break
            previous_request_started = time.monotonic()
            requested_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
            started = time.monotonic()
            if mode == "photo":
                photo = drone.take_photo(timeout=timeout_seconds)
                previous_photo_completed = time.monotonic()
                payload = photo.jpeg
                width, height = photo.width, photo.height
                duration = photo.transfer_seconds
                duration_basis = "ukaz-do-prejema-JPEG"
                extension = "jpg"
            else:
                frame = _wait_for_new_frame(reader, last_video_frame, started + timeout_seconds)
                last_video_frame = frame
                pixels = np.asarray(frame[:, :, :3]).copy()
                duration = time.monotonic() - started
                height, width = pixels.shape[:2]
                payload = encode_png_rgb(pixels)
                duration_basis = "zahteva-do-branja-slicice"
                extension = "png"

            filename = f"{datetime.now():%Y%m%d_%H%M%S_%f}_{mode}_{index + 1:03d}.{extension}"
            requested_quality = photo_quality if mode == "photo" else "not_applicable"
            record = CaptureMetadata(
                mode=mode, photo_quality=requested_quality, filename=filename,
                width=width, height=height, byte_size=len(payload), requested_at=requested_at,
                duration_seconds=duration, duration_basis=duration_basis,
            )
            if pending_write is not None:
                pending_write.result()
            if write_mode == "background":
                pending_write = writer.submit(_save_record, output_dir, metadata_path, payload, record)
            else:
                _save_record(output_dir, metadata_path, payload, record)
            results.append(CaptureResult(
                mode=mode, requested_photo_quality=requested_quality,
                filename=filename, requested_at=requested_at,
                capture_duration_seconds=duration, duration_basis=duration_basis,
                width=width, height=height, size_bytes=len(payload),
            ))
        if pending_write is not None:
            pending_write.result()
        series_capture_duration = time.monotonic() - series_capture_started
    results = [replace(result, warmup_duration_seconds=warmup_duration,
                       series_capture_duration_seconds=series_capture_duration)
               for result in results]
    return results


def _save_record(output_dir, metadata_path, payload, record):
    save_image_bytes(output_dir / record.filename, payload)
    append_capture_metadata(metadata_path, record)

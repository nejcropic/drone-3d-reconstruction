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
    latest_frame = reader.frame
    first_valid_at = None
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

    ``drone`` is an open public ``TelloDriver``. Photo uses its native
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
    results = []
    warmup_duration = None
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
        capture_started = time.monotonic()
        next_request_at = capture_started
        for index in range(count):
            if _stopped_before_request(next_request_at, stop_event):
                break
            next_request_at = time.monotonic() + interval_seconds
            requested_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
            started = time.monotonic()
            if mode == "photo":
                photo = drone.take_photo(timeout=timeout_seconds)
                next_request_at = max(next_request_at, time.monotonic() + post_transfer_delay_seconds)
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
            result = CaptureResult(
                mode=mode, requested_photo_quality=requested_quality,
                filename=filename, requested_at=requested_at,
                capture_duration_seconds=duration, duration_basis=duration_basis,
                width=width, height=height, size_bytes=len(payload),
            )
            if pending_write is not None:
                pending_write.result()
            if write_mode == "background":
                pending_write = writer.submit(_save_record, output_dir, payload, result)
            else:
                _save_record(output_dir, payload, result)
            results.append(result)
        if pending_write is not None:
            pending_write.result()
        capture_duration = time.monotonic() - capture_started
    return [replace(result, warmup_duration_seconds=warmup_duration,
                    series_capture_duration_seconds=capture_duration)
            for result in results]


def _stopped_before_request(deadline, stop_event):
    remaining = max(0.0, deadline - time.monotonic())
    if stop_event is not None:
        return stop_event.wait(remaining) or stop_event.is_set()
    if remaining:
        time.sleep(remaining)
    return False


def _save_record(output_dir, payload, result):
    save_image_bytes(output_dir / result.filename, payload)
    record = CaptureMetadata(
        mode=result.mode, photo_quality=result.requested_photo_quality, filename=result.filename,
        width=result.width, height=result.height, byte_size=result.size_bytes,
        requested_at=result.requested_at, duration_seconds=result.capture_duration_seconds,
        duration_basis=result.duration_basis,
    )
    append_capture_metadata(output_dir / "capture_metadata.csv", record)

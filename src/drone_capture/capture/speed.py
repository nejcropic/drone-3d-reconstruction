"""Offline reporting and serial native JPEG speed experiments; no flight calls."""

from concurrent.futures import ThreadPoolExecutor
from datetime import datetime
from io import BytesIO
from itertools import product
from pathlib import Path
import logging
import csv
import json
import random
import statistics
import time

from PIL import Image
import yaml

from .reliability import ensure_empty_output_dir, write_failure_report

logger = logging.getLogger(__name__)


def _save_checked(path, jpeg):
    started = time.monotonic()
    with path.open("xb") as stream:
        stream.write(jpeg)
    write_seconds = time.monotonic() - started
    with Image.open(path) as image:
        image.load()  # Full decoding, not merely checking the JPEG header.
        quantization = image.quantization
        quant_mean = statistics.mean(v for table in quantization.values() for v in table)
    return write_seconds, quant_mean


def run_photo_speed_test(drone, output_dir: Path, *, qualities=("low", "high"),
                         intervals=(0.0, 1.0), write_modes=("inline", "background"),
                         repeats=2, count=3, timeout=30.0, seed=42, condition="unchanged"):
    """One native session, randomized repeated blocks; abort on transfer error.

    Writes each successful request to measurements.csv immediately. One writer,
    at most one pending file; no overlapping photo requests or modified ACKs.
    Includes a discarded-from-ranking warmup photo per block to settle quality.
    Disk measurements include write/close, not durable fsync. Duplicate fragments
    indicate received repeats, not a measurement of total lost radio packets.
    """
    if (type(repeats) is not int or repeats < 1 or type(count) is not int or count < 2
            or not qualities or not intervals or not write_modes):
        raise ValueError("Test potrebuje ponovitve in vsaj dve sliki na kombinacijo.")
    from ..validation import validate_capture_interval, validate_capture_timeout, validate_photo_quality
    for quality in qualities:
        validate_photo_quality(quality)
    for interval in intervals:
        validate_capture_interval(interval)
    validate_capture_timeout(timeout)
    if any(mode not in ("inline", "background") for mode in write_modes):
        raise ValueError("Neveljaven način zapisovanja.")
    ensure_empty_output_dir(output_dir)
    combinations = list(product(qualities, intervals, write_modes))
    plan = [(repeat + 1, *combo) for repeat in range(repeats) for combo in combinations]
    random.Random(seed).shuffle(plan)
    (output_dir / "plan.json").write_text(json.dumps({"condition": condition,
        "seed": seed, "count": count, "plan": plan}, indent=2), encoding="utf-8")
    rows, blocks = [], []
    with (output_dir / "measurements.csv").open("x", newline="", encoding="utf-8") as stream:
        fields = ["block", "repeat", "quality", "interval", "write_mode", "index", "filename",
                  "requested_at", "start_gap_seconds", "request_seconds", "first_data_seconds",
                  "data_transfer_seconds", "validation_seconds", "data_packets", "duplicate_packets",
                  "bytes", "write_seconds", "quantization_mean"]
        csv_writer = csv.DictWriter(stream, fieldnames=fields)
        csv_writer.writeheader()
        stream.flush()
        for block, (repeat, quality, interval, write_mode) in enumerate(plan, 1):
            logger.info("[%s/%s] JPEG %s, interval %g s, zapis %s", block, len(plan), quality, interval, write_mode)
            drone.set_photo_quality(quality)
            try:
                warmup = drone.take_photo(timeout=timeout)
            except BaseException as exc:
                write_failure_report(output_dir, exc, context={
                    "test": "photo_speed", "phase": "block_warmup", "block": block,
                    "repeat": repeat, "quality": quality, "interval_seconds": interval,
                    "write_mode": write_mode, "successful_requests": len(rows),
                    "timeout_seconds": timeout,
                })
                raise
            _save_checked(output_dir / f"block_{block:02d}_warmup.jpg", warmup.jpeg)
            pending = None
            block_rows = []
            previous = None
            began = time.monotonic()

            def finish(item):
                row, future = item
                row["write_seconds"], row["quantization_mean"] = future.result()
                csv_writer.writerow(row)
                stream.flush()
                rows.append(row)
                block_rows.append(row)

            with ThreadPoolExecutor(max_workers=1) as writer:
                for index in range(count):
                    if previous is not None:
                        time.sleep(max(0, previous + interval - time.monotonic()))
                    now = time.monotonic()
                    requested_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
                    try:
                        photo = drone.take_photo(timeout=timeout)
                    except BaseException as exc:
                        if pending is not None:
                            finish(pending)
                            pending = None
                        write_failure_report(output_dir, exc, context={
                            "test": "photo_speed", "phase": "measured_photo", "block": block,
                            "repeat": repeat, "quality": quality, "interval_seconds": interval,
                            "write_mode": write_mode, "index": index + 1,
                            "successful_requests": len(rows), "timeout_seconds": timeout,
                        })
                        raise
                    filename = f"block_{block:02d}_{index + 1:03d}_{quality}.jpg"
                    row = dict(block=block, repeat=repeat, quality=quality, interval=interval,
                               write_mode=write_mode, index=index + 1, filename=filename,
                               requested_at=requested_at,
                               start_gap_seconds=now - previous if previous is not None else None,
                               request_seconds=time.monotonic() - now, bytes=len(photo.jpeg))
                    for field in ("first_data_seconds", "data_transfer_seconds", "validation_seconds",
                                  "data_packets", "duplicate_packets"):
                        row[field] = getattr(photo, field, None)
                    previous = now
                    if pending is not None:
                        finish(pending)
                        pending = None
                    future = writer.submit(_save_checked, output_dir / filename, photo.jpeg)
                    pending = row, future
                    if write_mode == "inline":
                        finish(pending)
                        pending = None
                if pending is not None:
                    finish(pending)
            elapsed = time.monotonic() - began
            blocks.append(dict(quality=quality, interval=interval, write_mode=write_mode,
                               repeat=repeat, seconds=elapsed, images=count,
                               seconds_per_image=elapsed / count))
            logger.info("  %s slik / %.2f s (%.3f s/sliko)", count, elapsed, elapsed / count)
            (output_dir / "blocks.json").write_text(json.dumps(blocks, indent=2), encoding="utf-8")
    summary = []
    for quality, interval, write_mode in combinations:
        selected = [b for b in blocks if (b["quality"], b["interval"], b["write_mode"]) ==
                    (quality, interval, write_mode)]
        data = [r for r in rows if (r["quality"], r["interval"], r["write_mode"]) ==
                (quality, interval, write_mode)]
        entry = dict(quality=quality, interval=interval, write_mode=write_mode,
                     seconds_per_image=statistics.median(b["seconds_per_image"] for b in selected),
                     block_range=[min(b["seconds_per_image"] for b in selected),
                                  max(b["seconds_per_image"] for b in selected)])
        for field in ("request_seconds", "first_data_seconds", "data_transfer_seconds",
                      "validation_seconds", "write_seconds", "bytes", "duplicate_packets", "quantization_mean"):
            values = [r[field] for r in data if r[field] is not None]
            entry[field] = statistics.median(values) if values else None
        summary.append(entry)
    summary.sort(key=lambda entry: entry["seconds_per_image"])
    (output_dir / "summary.json").write_text(json.dumps(summary, indent=2), encoding="utf-8")
    # Keep a separate winner per JPEG quality: speed alone cannot choose fidelity.
    recommendations = {}
    for quality in qualities:
        winner = next(s for s in summary if s["quality"] == quality)
        recommendations[quality] = {"drone": {"photo_quality": quality},
                                    "capture": {"mode": "photo", "interval_seconds": winner["interval"],
                                                "write_mode": winner["write_mode"]}}
    (output_dir / "recommended.yaml").write_text(yaml.safe_dump(recommendations, sort_keys=False), encoding="utf-8")
    return summary, recommendations

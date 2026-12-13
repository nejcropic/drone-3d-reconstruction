"""Reusable per-image and per-session statistics; no terminal or GUI behavior."""

from collections import defaultdict
from statistics import median

import numpy as np
from PIL import Image, ImageStat

from ..models import CaptureMetadata, ImageIndicators, SessionStatistics


def image_indicators(rgb_image: np.ndarray) -> ImageIndicators:
    """Return grayscale standard deviation and mean absolute Laplacian response."""
    gray_image = Image.fromarray(np.asarray(rgb_image[:, :, :3], dtype=np.uint8), mode="RGB").convert("L")
    contrast = ImageStat.Stat(gray_image).stddev[0]
    pixels = np.asarray(gray_image, dtype=np.float32)
    if min(pixels.shape) < 3:
        raise ValueError("Za Laplaceov filter je potrebna slika velikosti vsaj 3 × 3.")
    laplacian = (-4 * pixels[1:-1, 1:-1] + pixels[:-2, 1:-1] + pixels[2:, 1:-1]
                 + pixels[1:-1, :-2] + pixels[1:-1, 2:])
    edge_response = float(np.mean(np.abs(laplacian)))
    return ImageIndicators(contrast=contrast, edge_response=edge_response)


def summarize_capture_records(records: tuple[CaptureMetadata, ...] | list[CaptureMetadata]) -> list[dict]:
    """Summarize CSV metadata in the stable report shape used by prior comparisons."""
    groups = defaultdict(list)
    for record in records:
        groups[(record.mode, record.photo_quality, record.width, record.height,
                record.duration_basis)].append(record)
    summaries = []
    for (mode, quality, width, height, duration_basis), rows in groups.items():
        durations = [record.duration_seconds for record in rows if record.duration_seconds is not None]
        summary = {"mode": mode, "quality": quality, "width": width, "height": height,
                   "duration_basis": duration_basis,
                   "count": len(rows), "median_bytes": median(row.byte_size for row in rows)}
        summary["median_duration_seconds"] = median(durations) if durations else None
        summary["duration_range_seconds"] = [min(durations), max(durations)] if durations else None
        summaries.append(summary)
    return summaries


def analyze_capture_session(record_images) -> list[SessionStatistics]:
    """Consume ``(CaptureMetadata, RGB pixels)`` pairs and return grouped results."""
    grouped = defaultdict(list)
    for record, image in record_images:
        indicators = image_indicators(image)
        grouped[(record.mode, record.photo_quality, record.duration_basis)].append((record, indicators))

    result = []
    for (mode, quality, duration_basis), rows in sorted(grouped.items()):
        records = [row[0] for row in rows]
        contrasts = [row[1].contrast for row in rows]
        edges = [row[1].edge_response for row in rows]
        durations = [record.duration_seconds for record in records if record.duration_seconds is not None]
        result.append(SessionStatistics(
            mode=mode, photo_quality=quality, duration_basis=duration_basis, count=len(records),
            dimensions=tuple(sorted({f"{r.width}×{r.height}" for r in records})),
            median_bytes=median(r.byte_size for r in records),
            byte_range=(min(r.byte_size for r in records), max(r.byte_size for r in records)),
            median_duration_seconds=median(durations) if durations else float("nan"),
            duration_range_seconds=(min(durations), max(durations)) if durations else (float("nan"), float("nan")),
            median_contrast=median(contrasts), contrast_range=(min(contrasts), max(contrasts)),
            median_edge_response=median(edges), edge_response_range=(min(edges), max(edges)),
        ))
    return result

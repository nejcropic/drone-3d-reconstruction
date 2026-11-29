"""Image panels, contact sheets, registration, and detail crops for two sessions."""

from dataclasses import dataclass
import math

import cv2
import numpy as np
from PIL import Image, ImageDraw

from ..models import CaptureMetadata, CaptureSession
from .registration import align_images
from .statistics import summarize_capture_records

DETAIL_ZOOM = 3
CONTACT_LIMIT = 20


@dataclass(frozen=True)
class ComparisonArtifacts:
    report: dict
    overview: Image.Image
    contact_sheet: Image.Image
    aligned_view: Image.Image | None
    detail: Image.Image | None


def image_panel(images_bgr, labels, *, width=640):
    thumbnails = []
    for pixels in images_bgr:
        image = Image.fromarray(cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB))
        image.thumbnail((width, 480), Image.Resampling.LANCZOS)
        thumbnails.append(image)
    canvas = Image.new("RGB", (width * len(images_bgr), max(image.height for image in thumbnails) + 30), "white")
    draw = ImageDraw.Draw(canvas)
    for index, (image, label) in enumerate(zip(thumbnails, labels)):
        canvas.paste(image, (index * width, 30))
        draw.text((index * width + 6, 8), label, fill="black")
    return canvas


def contact_sheet(tiles_a, tiles_b) -> Image.Image:
    """Compose thumbnails already decoded by the storage layer."""
    groups = [tiles_a[:CONTACT_LIMIT], tiles_b[:CONTACT_LIMIT]]
    height = sum(math.ceil(len(group) / 5) for group in groups) * 265
    canvas = Image.new("RGB", (1600, max(height, 265)), "white")
    draw, offset = ImageDraw.Draw(canvas), 0
    for label, group in zip(("A", "B"), groups):
        for index, (record, pixels_rgb) in enumerate(group):
            image = Image.fromarray(pixels_rgb)
            x, y = (index % 5) * 320, offset + (index // 5) * 265
            canvas.paste(image, (x, y + 22))
            draw.text((x + 5, y + 4), f"{label} #{index + 1} {record.mode} {record.photo_quality}", fill="black")
        offset += math.ceil(len(group) / 5) * 265
    return canvas


def default_roi(image_bgr) -> tuple[int, int, int, int]:
    height, width = image_bgr.shape[:2]
    return width // 3, height // 3, width // 3, height // 3


def _labels(record_a, record_b, image_a, image_b):
    label_a = f"A: {record_a.mode} {record_a.photo_quality} | {image_a.shape[1]}x{image_a.shape[0]}"
    label_b = f"B: {record_b.mode} {record_b.photo_quality} | {image_b.shape[1]}x{image_b.shape[0]}"
    return label_a, label_b


def build_comparison(session_a: CaptureSession, session_b: CaptureSession,
                     record_a: CaptureMetadata, record_b: CaptureMetadata,
                     image_a_bgr: np.ndarray, image_b_bgr: np.ndarray, *,
                     contact_tiles_a, contact_tiles_b, roi=None,
                     registration=None, registration_error=None) -> ComparisonArtifacts:
    """Build comparison content in memory, reusing UI registration when supplied."""
    label_a, label_b = _labels(record_a, record_b, image_a_bgr, image_b_bgr)
    overview = image_panel([image_a_bgr, image_b_bgr], [label_a, label_b])
    sheet = contact_sheet(contact_tiles_a, contact_tiles_b)
    report = {
        "session_A": str(session_a.folder.resolve()),
        "session_B": str(session_b.folder.resolve()),
        "image_A": record_a.filename,
        "image_B": record_b.filename,
        "summary_A": summarize_capture_records(session_a.records),
        "summary_B": summarize_capture_records(session_b.records),
        "notes": [
            "A/B were captured at different times; neither is a ground-truth reference.",
            "Video cached-read time is not exposure or transfer latency.",
            "Review contact sheet for damaged frames; they are not auto-detected.",
            "Homography is an approximation for scenes with depth or motion.",
            "Both detail panels use Lanczos interpolation, without sharpening.",
        ],
    }
    if registration_error is not None:
        report["alignment_error"] = registration_error
        return ComparisonArtifacts(report, overview, sheet, None, None)
    aligned_view = detail = None
    try:
        transform, alignment = (registration if registration is not None
                                else align_images(image_a_bgr, image_b_bgr))
        report["alignment"] = alignment
        x, y, width, height = default_roi(image_b_bgr) if roi is None else roi
        if (width <= 0 or height <= 0 or x < 0 or y < 0
                or x + width > image_b_bgr.shape[1] or y + height > image_b_bgr.shape[0]):
            raise ValueError("Izrez je zunaj slike B.")
        inverse = np.linalg.inv(transform)
        output_size = (image_b_bgr.shape[1], image_b_bgr.shape[0])
        a_on_b = cv2.warpPerspective(image_a_bgr, inverse, output_size, flags=cv2.INTER_LANCZOS4)
        valid = cv2.warpPerspective(np.ones(image_a_bgr.shape[:2], dtype=np.uint8), inverse,
                                    output_size, flags=cv2.INTER_NEAREST)
        if float(valid[y:y + height, x:x + width].mean()) < 0.98:
            raise ValueError("Izbrani izrez ni v skupnem vidnem območju obeh slik.")
        zoom = min(DETAIL_ZOOM, 900 / width, 700 / height)
        crop_size = (round(width * zoom), round(height * zoom))
        crop_transform = np.array([[zoom, 0, -zoom * x], [0, zoom, -zoom * y], [0, 0, 1]], dtype=float)
        detail_a = cv2.warpPerspective(image_a_bgr, crop_transform @ inverse, crop_size,
                                       flags=cv2.INTER_LANCZOS4)
        detail_b = cv2.warpPerspective(image_b_bgr, crop_transform, crop_size, flags=cv2.INTER_LANCZOS4)
        detail = Image.new("RGB", (crop_size[0] * 2, crop_size[1] + 30), "white")
        draw = ImageDraw.Draw(detail)
        for index, (pixels, label) in enumerate(((detail_a, label_a), (detail_b, label_b))):
            pixels_rgb = cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)
            detail.paste(Image.fromarray(pixels_rgb), (index * crop_size[0], 30))
            draw.text((index * crop_size[0] + 6, 8), label, fill="black")
        b_display = image_b_bgr.copy()
        for image in (a_on_b, b_display):
            cv2.rectangle(image, (x, y), (x + width, y + height), (0, 180, 255), 2)
        aligned_view = image_panel([a_on_b, b_display], [label_a + " aligned to B", label_b])
        report.update(roi_on_B=[x, y, width, height], detail_zoom_relative_to_B=zoom)
    except (ValueError, np.linalg.LinAlgError, cv2.error) as exc:
        report["alignment_error"] = str(exc)
    return ComparisonArtifacts(report, overview, sheet, aligned_view, detail)

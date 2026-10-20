"""Learning template: inspect and gently preprocess DJI Tello images.

You write the image-processing parts; the file/folder and CSV plumbing is ready.
Original images are NEVER modified.

Recommended exercise order:
    1. calculate_metrics()
    2. classify_image()
    3. apply_gamma()
    4. apply_clahe_to_luminance()
    5. build_processed_image()

Install:
    python -m pip install opencv-python numpy

Run on a Tello session (the path may be either the session or its images folder):
    python tello_image_filter_learning_template.py "captures\\manual_session_DATE_TIME"

Start with --preview-only while learning:
    python tello_image_filter_learning_template.py "PATH" --preview-only
"""

from __future__ import annotations

import argparse
import csv
import shutil
from dataclasses import asdict, dataclass
from pathlib import Path

import cv2
import numpy as np


# Starting values only. Tune these after looking at your own good and bad images.
MIN_SHARPNESS = 70.0
MIN_BRIGHTNESS = 45.0
MAX_BRIGHTNESS = 210.0
MAX_DARK_FRACTION = 0.15
MAX_BRIGHT_FRACTION = 0.15
SUPPORTED_EXTENSIONS = {".png", ".jpg", ".jpeg"}


@dataclass
class Metrics:
    sharpness: float
    mean_brightness: float
    dark_fraction: float
    bright_fraction: float


@dataclass
class ReportRow:
    filename: str
    sharpness: float
    mean_brightness: float
    dark_fraction: float
    bright_fraction: float
    accepted: bool
    reason: str


def calculate_metrics(image: np.ndarray) -> Metrics:
    """Exercise 1: measure sharpness and exposure.

    Required steps:
      - Convert the BGR image to grayscale.
      - Sharpness = variance of cv2.Laplacian(gray, cv2.CV_64F).
      - Mean brightness = average grayscale value.
      - Dark fraction = fraction of pixels <= 5.
      - Bright fraction = fraction of pixels >= 250.

    Useful tools: cv2.cvtColor(), cv2.Laplacian(), np.mean().
    Return a Metrics object. Do not sharpen the image here: the Laplacian is
    being used as a measurement.
    """
    image_gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
    laplacian = cv2.Laplacian(image_gray, cv2.CV_64F)
    sharpness = float(laplacian.var())

    mean_brightness = float(image_gray.mean())
    dark_mask = image_gray <= 5
    bright_mask = image_gray >= 250

    dark_fraction = float(dark_mask.mean())
    bright_fraction = float(bright_mask.mean())

    return Metrics(
        sharpness=sharpness,
        mean_brightness=mean_brightness,
        dark_fraction=dark_fraction,
        bright_fraction=bright_fraction,
    )


def classify_image(metrics: Metrics) -> tuple[bool, str]:
    """Return whether an image is usable and its first rejection reason."""
    if metrics.sharpness < MIN_SHARPNESS:
        return False, "too_blurry"

    if metrics.mean_brightness < MIN_BRIGHTNESS:
        return False, "too_dark"

    if metrics.mean_brightness > MAX_BRIGHTNESS:
        return False, "too_bright"

    if metrics.dark_fraction > MAX_DARK_FRACTION:
        return False, "too_many_black_pixels"

    if metrics.bright_fraction > MAX_BRIGHT_FRACTION:
        return False, "too_many_white_pixels"

    return True, ""


def calculate_gamma(
    mean_brightness: float,
    target_brightness: float = 128.0,
) -> float:
    """Calculate a restrained gamma value for the target brightness."""

    safe_mean = float(np.clip(mean_brightness, 1.0, 254.0))
    safe_target = float(np.clip(target_brightness, 1.0, 254.0))

    gamma = np.log(safe_target / 255.0) / np.log(safe_mean / 255.0)

    # Keep corrections gentle and reasonably consistent between viewpoints.
    return float(np.clip(gamma, 0.8, 1.2))


def apply_gamma(image: np.ndarray, gamma: float) -> np.ndarray:
    """Apply gamma correction to an image using a lookup table.

    Gamma below 1 brightens the image; gamma above 1 darkens it.
    """
    if not np.isfinite(gamma) or gamma <= 0:
        raise ValueError("Gamma must be a finite number greater than zero")

    input_values = np.arange(256, dtype=np.float32)
    lookup_table = 255.0 * ((input_values / 255.0) ** gamma)
    lookup_table = np.clip(lookup_table, 0, 255).astype(np.uint8)

    return cv2.LUT(image, lookup_table)


def apply_clahe_to_luminance(
    image: np.ndarray,
    *,
    clip_limit: float = 1.5,
    tile_grid_size: tuple[int, int] = (8, 8),
) -> np.ndarray:
    """Improve local contrast in LAB luminance while preserving colours."""

    # Convert OpenCV's BGR image to LAB
    lab_image = cv2.cvtColor(image, cv2.COLOR_BGR2LAB)

    # Separate brightness from colour information
    luminance, channel_a, channel_b = cv2.split(lab_image)

    # Create the CLAHE processor
    clahe = cv2.createCLAHE(
        clipLimit=clip_limit,
        tileGridSize=tile_grid_size,
    )

    # Apply CLAHE only to brightness
    corrected_luminance = clahe.apply(luminance)

    # Recombine the corrected brightness with the original colours
    corrected_lab = cv2.merge((corrected_luminance, channel_a, channel_b))

    # Convert back to the normal OpenCV BGR format
    return cv2.cvtColor(corrected_lab, cv2.COLOR_LAB2BGR)


def build_processed_image(
    image: np.ndarray,
    metrics: Metrics,
) -> np.ndarray:
    """Build a gently corrected copy using gamma followed by mild CLAHE."""

    gamma = calculate_gamma(
        mean_brightness=metrics.mean_brightness,
        target_brightness=128.0,
    )

    gamma_corrected = apply_gamma(image, gamma)

    processed_image = apply_clahe_to_luminance(
        gamma_corrected,
        clip_limit=1.5,
        tile_grid_size=(8, 8),
    )

    return processed_image


def find_images(input_path: Path) -> list[Path]:
    """Ready-made plumbing: find images without modifying them."""
    input_path = input_path.resolve()
    images_dir = input_path / "images" if (input_path / "images").is_dir() else input_path
    if not images_dir.is_dir():
        raise FileNotFoundError(f"Image directory not found: {images_dir}")
    images = sorted(
        path
        for path in images_dir.iterdir()
        if path.is_file() and path.suffix.lower() in SUPPORTED_EXTENSIONS
    )
    if not images:
        raise FileNotFoundError(f"No PNG/JPG images found in: {images_dir}")
    return images


def process_folder(input_path: Path, output_dir: Path, preview_only: bool) -> None:
    """Ready-made plumbing: analyze, copy, process and write a CSV report."""
    image_paths = find_images(input_path)
    output_dir = output_dir.resolve()
    if output_dir.exists():
        raise FileExistsError(f"Output already exists: {output_dir}")

    accepted_originals = output_dir / "accepted_originals"
    processed = output_dir / "processed"
    rejected = output_dir / "rejected"
    for directory in (accepted_originals, processed, rejected):
        directory.mkdir(parents=True, exist_ok=False)

    rows: list[ReportRow] = []
    for number, source in enumerate(image_paths, start=1):
        image = cv2.imread(str(source), cv2.IMREAD_COLOR)
        if image is None:
            rows.append(ReportRow(source.name, 0, 0, 0, 0, False, "read_failed"))
            continue

        metrics = calculate_metrics(image)
        accepted, reason = classify_image(metrics)
        destination = accepted_originals if accepted else rejected
        shutil.copy2(source, destination / source.name)

        if accepted and not preview_only:
            corrected = build_processed_image(image, metrics)
            if not cv2.imwrite(str(processed / source.name), corrected):
                raise OSError(f"Could not write processed image: {source.name}")

        rows.append(ReportRow(source.name, **asdict(metrics), accepted=accepted, reason=reason))
        print(f"[{number:03}/{len(image_paths):03}] {source.name}: {reason or 'accepted'}")

    with (output_dir / "quality_report.csv").open("w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=list(asdict(rows[0]).keys()))
        writer.writeheader()
        writer.writerows(asdict(row) for row in rows)

    accepted_count = sum(row.accepted for row in rows)
    print(f"\nAnalyzed: {len(rows)} | accepted: {accepted_count} | rejected: {len(rows)-accepted_count}")
    print(f"Results: {output_dir}")


def parse_args() -> argparse.Namespace:
    parser = argparse.ArgumentParser(description="Learning template for Tello image filtering")
    parser.add_argument("input", type=Path, help="Capture session or images directory")
    parser.add_argument("--output", type=Path, default=Path("filter_learning_output"))
    parser.add_argument(
        "--preview-only",
        action="store_true",
        help="Measure and sort images but do not create corrected copies",
    )
    return parser.parse_args()


def main() -> int:
    args = parse_args()
    try:
        process_folder(args.input, args.output, args.preview_only)
    except (FileNotFoundError, FileExistsError, NotImplementedError, ValueError, OSError) as exc:
        print(f"\nStopped: {exc}")
        return 2
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

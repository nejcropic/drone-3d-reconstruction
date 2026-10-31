"""CSV capture metadata I/O and legacy-row normalization."""

import csv
import math
from pathlib import Path

from ..models import CaptureMetadata

CAPTURE_FIELDS = ["capture_mode", "requested_photo_quality", "filename", "width", "height",
                 "bytes", "requested_at", "capture_duration_seconds", "duration_basis"]
LEGACY_PHOTO_FIELDS = ["filename", "requested_quality", "width", "height", "bytes", "transfer_seconds"]


def _optional_int(value, field):
    if value in (None, ""):
        return None
    try:
        result = int(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Neveljavno celo število v polju {field}: {value!r}") from exc
    if result < 0:
        raise ValueError(f"Polje {field} ne sme biti negativno.")
    return result


def _optional_duration(row):
    value = row.get("capture_duration_seconds") or row.get("transfer_seconds") or row.get("elapsed_seconds")
    if value in (None, ""):
        return None
    try:
        duration = float(value)
    except (TypeError, ValueError) as exc:
        raise ValueError(f"Neveljavno trajanje zajema: {value!r}") from exc
    if not math.isfinite(duration) or duration < 0:
        raise ValueError(f"Trajanje zajema mora biti končno in nenegativno: {value!r}")
    return duration


def normalize_capture_row(row: dict) -> CaptureMetadata:
    """Map current and historical photo CSV columns to one data model."""
    filename = (row.get("filename") or "").strip()
    if not filename:
        raise ValueError("Metapodatkovna vrstica nima imena datoteke.")
    mode = (row.get("capture_mode") or "photo").strip()
    if mode not in ("photo", "video_frame"):
        raise ValueError(f"Nepodprt način zajema v metapodatkih: {mode!r}")
    quality = row.get("requested_photo_quality") or row.get("requested_quality") or "n/a"
    if mode == "video_frame":
        quality = "n/a"
    try:
        byte_size = _optional_int(row.get("bytes"), "bytes") or 0
    except ValueError:
        raise
    basis = row.get("duration_basis") or ("ukaz-do-prejema-JPEG" if mode == "photo" else "branje-video-sličice")
    return CaptureMetadata(
        mode=mode, photo_quality=quality, filename=filename,
        width=_optional_int(row.get("width"), "width"),
        height=_optional_int(row.get("height"), "height"),
        byte_size=byte_size,
        requested_at=row.get("requested_at") or None,
        duration_seconds=_optional_duration(row),
        duration_basis=basis,
    )


def read_capture_metadata(path: Path) -> list[CaptureMetadata]:
    """Read one CSV file. Legacy ``requested_quality``/``transfer_seconds`` rows are supported."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return [normalize_capture_row(row) for row in csv.DictReader(stream) if row.get("filename")]


def _row_from_record(record: CaptureMetadata) -> dict:
    return {
        "capture_mode": record.mode,
        "requested_photo_quality": record.photo_quality,
        "filename": record.filename,
        "width": record.width,
        "height": record.height,
        "bytes": record.byte_size,
        "requested_at": record.requested_at or "",
        "capture_duration_seconds": ("" if record.duration_seconds is None
                                      else f"{record.duration_seconds:.6f}"),
        "duration_basis": record.duration_basis,
    }


def append_capture_metadata(path: Path, record: CaptureMetadata) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    needs_header = not path.exists() or path.stat().st_size == 0
    with path.open("a", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=CAPTURE_FIELDS)
        if needs_header:
            writer.writeheader()
        writer.writerow(_row_from_record(record))


def append_legacy_photo_metrics(path: Path, record: CaptureMetadata) -> None:
    """Keep the single-photo example's historic CSV schema stable."""
    path.parent.mkdir(parents=True, exist_ok=True)
    needs_header = not path.exists() or path.stat().st_size == 0
    with path.open("a", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=LEGACY_PHOTO_FIELDS)
        if needs_header:
            writer.writeheader()
        writer.writerow({
            "filename": record.filename,
            "requested_quality": record.photo_quality,
            "width": record.width,
            "height": record.height,
            "bytes": record.byte_size,
            "transfer_seconds": record.duration_seconds,
        })

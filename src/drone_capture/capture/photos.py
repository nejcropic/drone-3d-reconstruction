"""Operations for saving original native JPEG photos."""

from datetime import datetime
from pathlib import Path

from ..models import CaptureMetadata
from ..storage import append_legacy_photo_metrics, save_image_bytes
from ..validation import validate_photo_quality


def save_photo(photo, photo_quality: str, output_dir: Path, *,
               requested_at: datetime | None = None, saved_at: datetime | None = None) -> CaptureMetadata:
    """Save a TelloDriver Photo's original bytes and append its legacy metrics row."""
    validate_photo_quality(photo_quality)
    saved_at = saved_at or datetime.now().astimezone()
    filename = f"tello_{saved_at:%Y%m%d_%H%M%S_%f}_{photo_quality}.jpg"
    save_image_bytes(output_dir / filename, photo.jpeg)
    record = CaptureMetadata(
        mode="photo", photo_quality=photo_quality, filename=filename,
        width=photo.width, height=photo.height, byte_size=len(photo.jpeg),
        requested_at=requested_at.isoformat(timespec="milliseconds") if requested_at else None,
        duration_seconds=photo.transfer_seconds, duration_basis="ukaz-do-prejema-JPEG",
    )
    append_legacy_photo_metrics(output_dir / "capture_metrics.csv", record)
    return record

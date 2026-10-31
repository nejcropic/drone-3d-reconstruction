"""Capture-folder discovery and session loading without terminal/UI dependencies."""

from dataclasses import replace
from pathlib import Path

from ..models import CaptureSession
from .images import image_dimensions, load_rgb_image, load_rgb_thumbnail
from .metadata import read_capture_metadata

METADATA_FILENAMES = ("capture_metadata.csv", "capture_metrics.csv")


def find_capture_metadata(folder: Path) -> Path | None:
    files = [folder / name for name in METADATA_FILENAMES if (folder / name).is_file()]
    return max(files, key=lambda item: (item.stat().st_mtime_ns, item.name)) if files else None


def discover_capture_folders(root: Path) -> list[Path]:
    """Return child folders newest-name-first, plus root if it owns a CSV."""
    folders = sorted((path for path in root.iterdir() if path.is_dir()),
                     key=lambda path: path.name, reverse=True) if root.is_dir() else []
    if find_capture_metadata(root):
        folders.append(root)
    return folders


def load_capture_session(folder: Path) -> CaptureSession:
    """Load one folder only and report missing images rather than printing/skipping silently."""
    metadata_path = find_capture_metadata(folder)
    if metadata_path is None:
        raise FileNotFoundError(f"V mapi ni metapodatkov: {folder}")
    records, missing = [], []
    for record in read_capture_metadata(metadata_path):
        image_path = folder / record.filename
        if not image_path.is_file():
            missing.append(record.filename)
            continue
        width, height = record.width, record.height
        if width is None or height is None:
            actual_width, actual_height = image_dimensions(image_path)
            width = actual_width if width is None else width
            height = actual_height if height is None else height
        size = record.byte_size or image_path.stat().st_size
        records.append(replace(record, width=width, height=height, byte_size=size))
    return CaptureSession(folder=folder, metadata_path=metadata_path,
                          records=tuple(records), missing_files=tuple(missing))


def iter_capture_images(session: CaptureSession):
    """Yield each existing session record with its RGB pixels, one image at a time."""
    for record in session.records:
        yield record, load_rgb_image(session.folder / record.filename)


def load_capture_thumbnails(session: CaptureSession, *, limit=20, size=(320, 240)):
    """Load at most ``limit`` resized report thumbnails, not full-sized originals."""
    return [(record, load_rgb_thumbnail(session.folder / record.filename, size=size))
            for record in session.records[:limit]]

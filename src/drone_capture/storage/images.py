"""Unicode-safe image file reading and byte-preserving writes."""

from io import BytesIO
from pathlib import Path

import cv2
import numpy as np
from PIL import Image


def load_rgb_image(path: Path) -> np.ndarray:
    """Read an image as an RGB uint8 array; PIL supports Unicode Windows paths."""
    with Image.open(path) as image:
        return np.asarray(image.convert("RGB")).copy()


def load_bgr_image(path: Path) -> np.ndarray:
    """Read an image as a BGR uint8 array for OpenCV algorithms."""
    return cv2.cvtColor(load_rgb_image(path), cv2.COLOR_RGB2BGR)


def image_dimensions(path: Path) -> tuple[int, int]:
    with Image.open(path) as image:
        return image.width, image.height


def load_rgb_thumbnail(path: Path, *, size=(320, 240)) -> np.ndarray:
    """Decode and reduce a report thumbnail without retaining the full image in memory."""
    with Image.open(path) as image:
        thumbnail = image.convert("RGB")
        thumbnail.thumbnail(size, Image.Resampling.LANCZOS)
        return np.asarray(thumbnail).copy()


def save_image_bytes(path: Path, payload: bytes) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    path.write_bytes(payload)


def save_bgr_image(path: Path, image: np.ndarray) -> None:
    path.parent.mkdir(parents=True, exist_ok=True)
    rgb = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
    Image.fromarray(rgb).save(path)


def encode_png_rgb(image: np.ndarray) -> bytes:
    """Encode an RGB array as PNG without resizing or changing pixel values."""
    buffer = BytesIO()
    Image.fromarray(np.asarray(image[:, :, :3], dtype=np.uint8), mode="RGB").save(buffer, format="PNG")
    return buffer.getvalue()

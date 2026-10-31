"""Questionary and OpenCV prompts for selecting session files and regions."""

import cv2
import questionary
from rich.console import Console
from rich.panel import Panel

from ..models import CaptureMetadata, CaptureSession
from ..storage.sessions import discover_capture_folders, find_capture_metadata, load_capture_session

console = Console()


def choose_capture_folder(root):
    folders = discover_capture_folders(root)
    if not any(find_capture_metadata(folder) for folder in folders):
        console.print(Panel(
            f"Ni metapodatkov v [path]{root}[/path]. Najprej shrani posnetke z zajemnim primerom.",
            title="Ni sej", border_style="yellow"))
        return None
    choices = [questionary.Choice(
        title=folder.name if folder != root else "photos/ (posamezni zajemi)", value=folder,
        disabled=None if find_capture_metadata(folder) else "brez CSV metapodatkov")
        for folder in folders]
    return questionary.select("Katero mapo zajema želiš uporabiti?", choices=choices).ask()


def choose_capture_image(session: CaptureSession, label: str) -> CaptureMetadata | None:
    choices = [questionary.Choice(
        f"{index + 1}: {record.mode} / {record.photo_quality} — {record.filename}", value=index)
        for index, record in enumerate(session.records)]
    if not choices:
        return None
    index = questionary.select(f"{label}: kateri posnetek naj poravnam?", choices=choices,
                               default=len(choices) // 2).ask()
    return session.records[index] if index is not None else None


def choose_roi(image_bgr):
    """Interactively return an image-B crop; Escape or declining gives center-third ROI."""
    height, width = image_bgr.shape[:2]
    default = (width // 3, height // 3, width // 3, height // 3)
    if not questionary.confirm("Želiš z miško izbrati območje detajla na sliki B?", default=True).ask():
        return default
    scale = min(1.0, 960 / width, 720 / height)
    preview = cv2.resize(image_bgr, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
    console.print("Z miško označi pravokotnik. ENTER potrdi, Esc uporabi sredinski izrez.")
    try:
        selected = cv2.selectROI("Select detail on B | ENTER: confirm | Esc: default", preview,
                                 showCrosshair=True, fromCenter=False)
    finally:
        cv2.destroyAllWindows()
    if not selected[2] or not selected[3]:
        return default
    x, y, crop_width, crop_height = [round(value / scale) for value in selected]
    return x, y, min(crop_width, width - x), min(crop_height, height - y)

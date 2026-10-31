"""Summarize saved capture metrics and simple image detail indicators."""

import csv
from pathlib import Path
from statistics import median

import numpy as np
import questionary
from PIL import Image, ImageStat
from rich.console import Console
from rich.panel import Panel
from rich.table import Table

ROOT = Path(__file__).resolve().parents[2]
PHOTO_DIR = ROOT / "data" / "photos"
console = Console()


def image_indicators(path: Path) -> tuple[float, float]:
    """Return grayscale contrast (stddev) and mean absolute Laplacian response."""
    with Image.open(path) as image:
        gray = image.convert("L")
        contrast = ImageStat.Stat(gray).stddev[0]
        pixels = np.asarray(gray, dtype=np.float32)
    laplacian = (-4 * pixels + np.roll(pixels, 1, 0) + np.roll(pixels, -1, 0)
                 + np.roll(pixels, 1, 1) + np.roll(pixels, -1, 1))
    return contrast, float(np.mean(np.abs(laplacian[1:-1, 1:-1])))


def summarize(values):
    return median(values), min(values), max(values)


def format_summary(values, *, unit="", decimals=2):
    center, low, high = summarize(values)
    number = f"{{:,.{decimals}f}}"
    if decimals == 0:
        number = "{:,.0f}"
    return f"{number.format(center)}{unit}  [{number.format(low)}–{number.format(high)}{unit}]"


def find_metrics(photo_dir: Path) -> Path | None:
    """Find metadata in exactly this folder, never silently select another run."""
    files = [photo_dir / name for name in ("capture_metrics.csv", "capture_metadata.csv")
             if (photo_dir / name).is_file()]
    return max(files, key=lambda path: (path.stat().st_mtime_ns, str(path))) if files else None


def select_capture_folder(photo_dir: Path) -> Path | None:
    folders = sorted((path for path in photo_dir.iterdir() if path.is_dir()),
                     key=lambda path: path.name, reverse=True) if photo_dir.is_dir() else []
    if find_metrics(photo_dir):
        folders.append(photo_dir)
    if not any(find_metrics(folder) for folder in folders):
        console.print(Panel(
            f"Ni meritev v [path]{photo_dir}[/path]. Najprej uspešno zajemi fotografije.",
            title="Ni podatkov", border_style="yellow"))
        return None
    choices = [questionary.Choice(
        title=folder.name if folder != photo_dir else "photos/ (posamezni zajemi)",
        value=folder, disabled=None if find_metrics(folder) else "brez CSV meritev") for folder in folders]
    return questionary.select("Katero mapo zajema želiš analizirati?", choices=choices).ask()


def main():
    folder = select_capture_folder(PHOTO_DIR)
    if folder is None:
        return
    metrics_csv = find_metrics(folder)
    if metrics_csv is None:
        print(f"V izbrani mapi ni CSV meritev: {folder}")
        return
    console.print(Panel(f"[path]{metrics_csv}[/path]", title="Analiza zajema", border_style="cyan"))
    grouped = {"high": [], "low": []}
    with metrics_csv.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            quality = row.get("requested_quality")
            path = metrics_csv.parent / row["filename"]
            if quality not in grouped or not path.is_file():
                continue
            contrast, sharpness = image_indicators(path)
            grouped[quality].append({"bytes": int(row["bytes"]),
                                     "transfer": float(row["transfer_seconds"]),
                                     "contrast": contrast, "sharpness": sharpness})

    table = Table(title="Povzetek fotografij", header_style="bold cyan", show_lines=True)
    table.add_column("Kakovost", style="bold")
    table.add_column("Št.", justify="right")
    table.add_column("Velikost JPEG", justify="right")
    table.add_column("Zahteva–prejem", justify="right")
    table.add_column("Kontrast sivin", justify="right")
    table.add_column("Odziv robov", justify="right")

    for quality, records in grouped.items():
        if not records:
            console.print(f"[yellow]{quality}:[/] v izbrani seji ni najdenih fotografij.")
            continue
        table.add_row(
            quality,
            str(len(records)),
            format_summary([item["bytes"] for item in records], unit=" B", decimals=0),
            format_summary([item["transfer"] for item in records], unit=" s"),
            format_summary([item["contrast"] for item in records]),
            format_summary([item["sharpness"] for item in records]),
        )
    console.print(table)
    console.print(Panel(
        "Kontrast in odziv robov sta opisna kazalnika, ne merilo kakovosti rekonstrukcije.\n"
        "Čas zahteva–prejem vključuje ukaz in prenos; čas ekspozicije ni na voljo.",
        title="Opombe", border_style="dim"))


if __name__ == "__main__":
    main()

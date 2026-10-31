"""Compare saved photo and video-frame captures from one selected session."""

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
    number = "{:,.0f}" if decimals == 0 else f"{{:,.{decimals}f}}"
    return f"{number.format(center)}{unit}  [{number.format(low)}–{number.format(high)}{unit}]"


def find_metrics(photo_dir: Path) -> Path | None:
    """Find metadata in exactly this folder; never merge different sessions."""
    files = [photo_dir / name for name in ("capture_metadata.csv", "capture_metrics.csv")
             if (photo_dir / name).is_file()]
    return max(files, key=lambda path: (path.stat().st_mtime_ns, path.name)) if files else None


def select_capture_folder(photo_dir: Path) -> Path | None:
    folders = sorted((path for path in photo_dir.iterdir() if path.is_dir()),
                     key=lambda path: path.name, reverse=True) if photo_dir.is_dir() else []
    if find_metrics(photo_dir):
        folders.append(photo_dir)
    if not any(find_metrics(folder) for folder in folders):
        console.print(Panel(
            f"Ni meritev v [path]{photo_dir}[/path]. Najprej uspešno zajemi posnetke.",
            title="Ni podatkov", border_style="yellow"))
        return None
    choices = [questionary.Choice(
        title=folder.name if folder != photo_dir else "photos/ (posamezni zajemi)",
        value=folder, disabled=None if find_metrics(folder) else "brez CSV meritev")
        for folder in folders]
    return questionary.select("Katero mapo zajema želiš analizirati?", choices=choices).ask()


def _read_records(metrics_csv: Path):
    grouped = {}
    with metrics_csv.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            filename = row.get("filename")
            if not filename:
                continue
            image_path = metrics_csv.parent / filename
            if not image_path.is_file():
                continue
            mode = row.get("capture_mode") or "photo"  # legacy CSVs contain photos only
            quality = row.get("requested_photo_quality") or row.get("requested_quality") or "n/a"
            if mode == "video_frame":
                quality = "n/a"
            duration_raw = row.get("capture_duration_seconds") or row.get("transfer_seconds")
            if not duration_raw:
                continue
            try:
                duration = float(duration_raw)
                size = int(row.get("bytes") or image_path.stat().st_size)
            except (TypeError, ValueError):
                continue
            contrast, sharpness = image_indicators(image_path)
            with Image.open(image_path) as image:
                dimensions = f"{image.width}×{image.height}"
            record = {"size": size, "duration": duration, "dimensions": dimensions,
                      "contrast": contrast, "sharpness": sharpness,
                      "basis": row.get("duration_basis") or "zahteva-do-prejema-JPEG"}
            grouped.setdefault((mode, quality), []).append(record)
    return grouped


def main():
    folder = select_capture_folder(PHOTO_DIR)
    if folder is None:
        return
    metrics_csv = find_metrics(folder)
    if metrics_csv is None:
        console.print(f"[yellow]V izbrani mapi ni CSV meritev:[/] {folder}")
        return

    console.print(Panel(f"[path]{metrics_csv}[/path]", title="Analiza izbrane seje", border_style="cyan"))
    grouped = _read_records(metrics_csv)
    if not grouped:
        console.print("[yellow]V CSV-ju ni vrstic z obstoječimi slikami.[/]")
        return

    table = Table(title="Primerjava zajema", header_style="bold cyan", show_lines=True)
    table.add_column("Način", style="bold")
    table.add_column("JPEG kakovost", justify="center")
    table.add_column("N", justify="right")
    table.add_column("Ločljivost", justify="right")
    table.add_column("Velikost", justify="right")
    table.add_column("Trajanje zajema", justify="right")
    table.add_column("Kontrast", justify="right")
    table.add_column("Odziv robov", justify="right")
    for (mode, quality), records in sorted(grouped.items()):
        dimensions = ", ".join(sorted({item["dimensions"] for item in records}))
        table.add_row(
            mode, quality, str(len(records)), dimensions,
            format_summary([item["size"] for item in records], unit=" B", decimals=0),
            format_summary([item["duration"] for item in records], unit=" s"),
            format_summary([item["contrast"] for item in records]),
            format_summary([item["sharpness"] for item in records]),
        )
    console.print(table)
    bases = sorted({item["basis"] for records in grouped.values() for item in records})
    console.print(Panel(
        "JPEG: trajanje meri ukaz do prejema celotne datoteke. Video: sličica je lahko že v predpomnilniku; branje zato ni neposredno primerljivo.\n"
        "Noben čas ni timestamp ekspozicije. Kontrast in odziv robov sta opisna kazalnika, ne merilo kakovosti rekonstrukcije.\n"
        f"Osnova trajanja v CSV: {', '.join(bases)}",
        title="Kako brati rezultate", border_style="dim"))


if __name__ == "__main__":
    main()

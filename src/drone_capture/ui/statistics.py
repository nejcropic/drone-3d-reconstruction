"""Rich interface for choosing and displaying one session's statistics."""

from pathlib import Path

from rich.console import Console
from rich.panel import Panel
from rich.table import Table

from ..analysis.statistics import analyze_capture_session
from ..storage.sessions import iter_capture_images, load_capture_session
from .sessions import choose_capture_folder

console = Console()


def _format(center, bounds, unit="", decimals=2):
    template = "{:,.0f}" if decimals == 0 else f"{{:,.{decimals}f}}"
    return f"{template.format(center)}{unit}  [{template.format(bounds[0])}–{template.format(bounds[1])}{unit}]"


def run_statistics(photo_root: Path):
    """Prompt for one folder, display its results, and also return structured statistics."""
    folder = choose_capture_folder(photo_root)
    if folder is None:
        return []
    session = load_capture_session(folder)
    console.print(Panel(f"[path]{session.metadata_path}[/path]", title="Izbrana seja", border_style="cyan"))
    for missing in session.missing_files:
        console.print(f"[yellow]Manjkajoča slika, preskočena:[/] {missing}")
    results = analyze_capture_session(iter_capture_images(session))
    if not results:
        console.print("[yellow]V seji ni uporabnih slik.[/]")
        return results

    table = Table(title="Povzetek zajema", header_style="bold cyan", show_lines=True)
    for label, justify in (("Način", "left"), ("JPEG", "center"), ("Osnova časa", "left"), ("N", "right"),
                           ("Ločljivost", "right"), ("Velikost", "right"),
                           ("Trajanje", "right"), ("Kontrast", "right"), ("Odziv robov", "right")):
        table.add_column(label, justify=justify)
    for item in results:
        table.add_row(item.mode, item.photo_quality, item.duration_basis, str(item.count), ", ".join(item.dimensions),
                      _format(item.median_bytes, item.byte_range, " B", 0),
                      _format(item.median_duration_seconds, item.duration_range_seconds, " s"),
                      _format(item.median_contrast, item.contrast_range),
                      _format(item.median_edge_response, item.edge_response_range))
    console.print(table)
    console.print(Panel(
        "JPEG trajanje meri ukaz do prejema datoteke. Video sličica je lahko v predpomnilniku, "
        "zato branje ni primerljivo s prenosom JPEG-a. Noben čas ni timestamp ekspozicije. "
        "Kontrast in odziv robov sta opisna, ne merilo kakovosti rekonstrukcije.",
        title="Omejitve meritev", border_style="dim"))
    return results

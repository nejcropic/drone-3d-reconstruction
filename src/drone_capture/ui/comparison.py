"""Interactive session/image/ROI selection and Rich display for comparisons."""

from datetime import datetime
import os
from pathlib import Path

import cv2
from rich.console import Console
from rich.table import Table
import questionary

from ..analysis.comparison import build_comparison
from ..analysis.registration import align_images
from ..storage.images import load_bgr_image
from ..storage.sessions import load_capture_session
from ..storage.sessions import load_capture_thumbnails
from ..storage.comparison import write_comparison_artifacts
from .sessions import choose_capture_folder, choose_capture_image, choose_roi

console = Console()


def run_comparison(photo_root: Path, output_root: Path):
    """Interactively choose two sessions and produce a local comparison report."""
    console.print("Primerjava shranjenih posnetkov. Brez Wi-Fi povezovanja ali krmiljenja drona.")
    console.print("[bold]Izberi set A (priporočeno: photo).[/bold]")
    folder_a = choose_capture_folder(photo_root)
    if folder_a is None:
        return None
    console.print("[bold]Izberi set B (priporočeno: video_frame).[/bold]")
    folder_b = choose_capture_folder(photo_root)
    if folder_b is None:
        return None
    session_a, session_b = load_capture_session(folder_a), load_capture_session(folder_b)
    for label, session in (("A", session_a), ("B", session_b)):
        for missing in session.missing_files:
            console.print(f"[yellow]{label}: manjkajoča slika, preskočena:[/] {missing}")
        if not session.records:
            raise ValueError(f"Set {label} ne vsebuje uporabnih slik.")
    console.print("Privzeto je izbrana sredinska sličica. Pri videu preglej morebitne poškodovane začetne sličice.")
    record_a = choose_capture_image(session_a, "A")
    if record_a is None:
        return None
    record_b = choose_capture_image(session_b, "B")
    if record_b is None:
        return None
    image_a = load_bgr_image(session_a.folder / record_a.filename)
    image_b = load_bgr_image(session_b.folder / record_b.filename)
    registration, registration_error = None, None
    try:
        registration = align_images(image_a, image_b)
    except (ValueError, cv2.error) as exc:
        registration_error = str(exc)
        roi = None
    else:
        roi = choose_roi(image_b)
    artifacts = build_comparison(
        session_a, session_b, record_a, record_b, image_a, image_b,
        contact_tiles_a=load_capture_thumbnails(session_a),
        contact_tiles_b=load_capture_thumbnails(session_b), roi=roi,
        registration=registration, registration_error=registration_error,
    )
    alignment = artifacts.report.get("alignment")
    if alignment:
        console.print(f"Poravnava: {alignment['inliers']}/{alignment['matches']} skladnih značilnic.",
                      style="green")
    else:
        console.print(f"Poravnava ni uspela; pregledne slike bodo ohranjene: "
                      f"{artifacts.report.get('alignment_error')}", style="yellow")

    table = Table(title="Meritve izbranih sej")
    for heading in ('Set', 'Na\u010din', 'JPEG', 'Osnova \u010dasa', 'N', 'Lo\u010dljivost', 'Mediana B', 'Mediana s'):
        table.add_column(heading)
    for label in ("A", "B"):
        for group in artifacts.report[f"summary_{label}"]:
            duration = group["median_duration_seconds"]
            table.add_row(label, group["mode"], group["quality"], group["duration_basis"], str(group["count"]),
                          f"{group['width']}x{group['height']}", f"{group['median_bytes']:,.0f}",
                          "n/a" if duration is None else f"{duration:.3f}")
    console.print(table)
    console.print("Tabela povzema vse posnetke sej; slikovni izrezi primerjajo samo izbrani par.")
    output = output_root / f"comparison_{datetime.now():%Y%m%d_%H%M%S_%f}"
    write_comparison_artifacts(artifacts, output)
    console.print(f"[bold]Rezultati:[/bold] {output.resolve()}")
    if os.name == "nt" and questionary.confirm("Odpreti mapo z rezultati?", default=True).ask():
        os.startfile(output.resolve())
    return artifacts.report

"""Writing comparison images and their human-readable/JSON reports."""

from __future__ import annotations

import json
from pathlib import Path
from typing import TYPE_CHECKING

if TYPE_CHECKING:
    from ..analysis.comparison import ComparisonArtifacts

CONTACT_LIMIT = 20


def write_comparison_artifacts(artifacts: ComparisonArtifacts, output: Path) -> Path:
    """Write a completed in-memory comparison into a new directory."""
    output.mkdir(parents=True, exist_ok=False)
    artifacts.overview.save(output / "overview.png")
    artifacts.contact_sheet.save(output / "all_images.jpg", quality=95)
    if artifacts.aligned_view is not None:
        artifacts.aligned_view.save(output / "aligned_view.png")
    if artifacts.detail is not None:
        artifacts.detail.save(output / "detail.png")
    (output / "summary.json").write_text(
        json.dumps(artifacts.report, indent=2, ensure_ascii=False), encoding="utf-8")
    lines = [
        "# Primerjava zajemov",
        f"\nA: {artifacts.report['session_A']}",
        f"\nB: {artifacts.report['session_B']}",
        "\n- overview.png: enaka prikazna širina, različna izvorna kadra.",
        f"- all_images.jpg: do {CONTACT_LIMIT} sličic iz vsake seje za pregled napak.",
        "- aligned_view.png: A poravnan v kader B, označen izbrani detajl (če poravnava uspe).",
        "- detail.png: isto fizično območje; oba izreza z enako interpolacijo, brez ostrenja.",
        "- summary.json: meritve vseh slik, izbrana para, transformacija in morebitna napaka.",
        "\nČas branja video predpomnilnika ni čas prenosa ali ekspozicije. Več pik ali višji",
        "odziv robov ne dokazuje boljše rekonstrukcije. Premikajočega motiva ne primerjaj pixelwise.",
        "Preveri poravnavo na predmetu; globinska scena lahko povzroči lokalne napake.",
    ]
    (output / "README.md").write_text("\n".join(lines) + "\n", encoding="utf-8")
    return output

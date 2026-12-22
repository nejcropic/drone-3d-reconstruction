"""Interactive entry point for offline capture analysis."""

from datetime import datetime
from functools import partial
from pathlib import Path

import questionary
from rich.console import Console
from rich.table import Table
from rich.text import Text

from drone_capture.analysis._trajectory_chart import write_trajectory
from drone_capture.analysis.orbits import compare_orbits as export_orbit_comparison, discover_orbits
from drone_capture.ui._launcher import run_menu, run_python
from drone_capture.ui.workflow_menu import comparison_menu, reconstruction_menu, session_tool_menu


ROOT = Path(__file__).resolve().parent
console = Console()
error_console = Console(stderr=True)


def replay_archive(root: Path) -> None:
    output = root / "data" / "orbit_replay" / f"replay_{datetime.now():%Y%m%d_%H%M%S_%f}"
    run_python(root, "-m", "scripts.simulation.replay_orbit", "--output", str(output))
    console.print(f"Rezultati predvajanja so v {output}", style="green", markup=False, soft_wrap=True)


def compare_orbits(root: Path) -> None:
    sources = discover_orbits(root)
    if not sources:
        error_console.print(
            "Ni dnevnikov obletov. Dodaj flight.csv in capture_metadata.csv v data/orbits/<seja>/.",
            style="yellow",
        )
        return
    selected = questionary.checkbox(
        "Izberi oblete s preslednico in potrdi z Enter",
        choices=[questionary.Choice(source.name, value=source) for source in sources],
    ).ask()
    if not selected:
        return
    output = root / "data" / "analysis" / f"orbits_{datetime.now():%Y%m%d_%H%M%S_%f}"
    try:
        reports = export_orbit_comparison(selected, output)
    except (ValueError, OSError) as error:
        error_console.print(f"Primerjava obletov ni uspela. {error}", style="red", markup=False)
        return

    table = Table("Seja", "Odmik položaja RMSE (mm)", "Zasuk RMSE (°)", "Uporabne slike",
                  "Razpon zajema (s)", header_style="bold cyan")
    for report in reports:
        if report.source.reference_basis == "logged" and any(sample.position for sample in report.samples):
            graph = report.source.flight.with_name("trajectory.html")
            try:
                if not graph.exists():
                    samples = [(sample.elapsed, sample.position) for sample in report.samples]
                    write_trajectory(samples, graph)
                console.print(f"3D graf trajektorije je v {graph}", style="green", markup=False, soft_wrap=True)
            except FileExistsError:
                console.print(f"3D graf trajektorije že obstaja v {graph}", markup=False, soft_wrap=True)
            except OSError as error:
                error_console.print(f"3D grafa ni bilo mogoče zapisati. {error}", style="red", markup=False)
        summary = report.summary
        position = summary["position_rmse_m"]
        yaw = summary["yaw_rmse_deg"]
        span = summary["capture_span_s"]
        table.add_row(
            Text(report.source.name), "[yellow]—[/]" if position is None else f"{position * 1000:.2f}",
            "[yellow]—[/]" if yaw is None else f"{yaw:.2f}", str(summary["usable_images"]),
            "[yellow]—[/]" if span is None else f"{span:.2f}",
        )
    console.print(table)
    if any(report.source.reference_basis == "measured_angle" for report in reports):
        console.print("Janov arhiv uporablja referenco, določeno iz dejansko doseženega kota.")
    console.print(f"Rezultati primerjave so v {output}", style="green", markup=False, soft_wrap=True)


def main(root: Path = ROOT) -> None:
    run_menu("Analiza zajema", {
        "Statistika zajema": "examples.capturing.capture_statistics",
        "Primerjava posnetkov": "examples.capturing.compare_captures",
        "Primerjava obletov": partial(compare_orbits, root),
        "3D-rekonstrukcija – nov ali obstoječ workflow": partial(reconstruction_menu, root),
        "Združi lete istega objekta v eno sejo": partial(
            session_tool_menu, root, "scripts.reconstruction.merge_sessions",
            {"": "Mape letov (loči s podpičjem)"}, "Nova mapa seje", "merged"),
        "Primerjava rekonstrukcijskih workflowov": partial(comparison_menu, root),
        "Primerjava osnovne in izboljšane strategije": partial(
            session_tool_menu, root, "scripts.reconstruction.compare_strategies",
            {"--baseline": "Workflowi osnovne strategije (loči s podpičjem)",
             "--improved": "Workflowi izboljšane strategije (loči s podpičjem)"}, "Nova mapa primerjave", "strategies"),
        "Analiza kratkih preizkusov regulatorja": partial(comparison_menu, root, hold=True),
        "Predvajaj arhivski zapis obleta": partial(replay_archive, root),
    }, root)


if __name__ == "__main__":
    main()

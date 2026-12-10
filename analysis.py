"""Interactive entry point for offline capture analysis."""

from datetime import datetime
from functools import partial
from pathlib import Path
import sys

import questionary
from rich.console import Console
from rich.table import Table

from drone_capture.analysis._trajectory_chart import write_trajectory
from drone_capture.analysis.orbits import compare_orbits as export_orbit_comparison, discover_orbits
from drone_capture.ui._launcher import run_menu, run_python


ROOT = Path(__file__).resolve().parent


def replay_archive(root: Path) -> None:
    output = root / "data" / "orbit_replay" / f"replay_{datetime.now():%Y%m%d_%H%M%S_%f}"
    run_python(root, "scripts/replay_orbit.py", "--output", str(output))
    print(f"Rezultati predvajanja so v {output}")


def compare_orbits(root: Path) -> None:
    sources = discover_orbits(root)
    if not sources:
        print("Ni dnevnikov obletov. Dodaj flight.csv in capture_metadata.csv v data/orbits/<seja>/.",
              file=sys.stderr)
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
        print(f"Primerjava obletov ni uspela. {error}", file=sys.stderr)
        return

    table = Table("Seja", "Odmik položaja RMSE (mm)", "Zasuk RMSE (°)", "Uporabne slike", "Razpon zajema (s)")
    for report in reports:
        if report.source.reference_basis == "logged" and any(sample.position for sample in report.samples):
            graph = report.source.flight.with_name("trajectory.html")
            try:
                if not graph.exists():
                    samples = [(sample.elapsed, sample.position) for sample in report.samples]
                    write_trajectory(samples, graph)
                print(f"3D graf trajektorije je v {graph}")
            except FileExistsError:
                print(f"3D graf trajektorije že obstaja v {graph}")
            except ModuleNotFoundError as error:
                if error.name != "plotly":
                    raise
                print("Za 3D graf zaženi uv run --locked --extra trajectory python analysis.py")
            except OSError as error:
                print(f"3D grafa ni bilo mogoče zapisati. {error}", file=sys.stderr)
        summary = report.summary
        position = summary["position_rmse_m"]
        yaw = summary["yaw_rmse_deg"]
        span = summary["capture_span_s"]
        table.add_row(
            report.source.name, "—" if position is None else f"{position * 1000:.2f}",
            "—" if yaw is None else f"{yaw:.2f}", str(summary["usable_images"]),
            "—" if span is None else f"{span:.2f}",
        )
    Console().print(table)
    if any(report.source.reference_basis == "measured_angle" for report in reports):
        print("Janov arhiv uporablja referenco, določeno iz dejansko doseženega kota.")
    print(f"Rezultati primerjave so v {output}")


def main(root: Path = ROOT) -> None:
    run_menu("Analiza zajema", {
        "Statistika zajema": "examples.capturing.capture_statistics",
        "Primerjava posnetkov": "examples.capturing.compare_captures",
        "Primerjava obletov": partial(compare_orbits, root),
        "Predvajaj arhivski zapis obleta": partial(replay_archive, root),
    }, root)


if __name__ == "__main__":
    main()

"""Interactive entry point for planning, capture, and ground checks."""

from datetime import datetime
from functools import partial
import os
from pathlib import Path
import subprocess

import questionary

from drone_capture.logging_config import CONSOLE_LEVEL_ENV
from drone_capture.ui._launcher import run_menu, run_python
from drone_capture.ui.workflow_menu import new_output


ROOT = Path(__file__).resolve().parent


def save_trajectory(root: Path) -> None:
    output = root / "data" / "trajectory" / f"trajectory_{datetime.now():%Y%m%d_%H%M%S_%f}.csv"
    output.parent.mkdir(parents=True, exist_ok=True)
    stream = output.open("x", encoding="utf-8", newline="")
    try:
        with stream:
            run_python(root, "-m", "examples.drone.plan_capture_trajectory", stdout=stream)
    except (subprocess.CalledProcessError, OSError, KeyboardInterrupt):
        output.unlink(missing_ok=True)
        raise
    print(f"Načrt poti je shranjen v {output}")


def main(root: Path = ROOT) -> None:
    environment = None

    def select_console_level() -> None:
        nonlocal environment
        choices = {"INFO – pomembni koraki": "INFO", "DEBUG – podrobnosti": "DEBUG"}
        choice = questionary.select("Nivo logiranja v terminalu", choices=list(choices)).ask()
        if choice is not None:
            console_level = choices[choice]
            environment = {**os.environ, CONSOLE_LEVEL_ENV: console_level}
            print(f"Nivo logiranja v terminalu: {console_level}")

    def run_measurement(module: str, *arguments: str) -> None:
        run_python(root, "-m", module, *arguments, env=environment)

    def simulate_orbit() -> None:
        run_measurement("scripts.simulation.acquire_orbit", str(new_output(root, "simulation")), "--compare")

    def compare_trajectories() -> None:
        run_measurement("scripts.simulation.compare_trajectories", str(new_output(root, "trajectories")))

    run_menu("Meritve in zajem", {
        "Načrt poti v CSV – brez povezave": partial(save_trajectory, root),
        "Preveri OptiTrack – pasivni sprejem": partial(run_measurement, "examples.optitrack.check_optitrack"),
        "Snemaj poze OptiTrack – pasivni sprejem": partial(run_measurement, "examples.optitrack.record_optitrack"),
        "Kalibriraj OptiTrack – odziv FB in LR (SDK LET)": partial(
            run_measurement, "examples.drone.optitrack_calibration"),
        "Preizkus OptiTrack – premik 10 cm in pristanek (SDK LET)": partial(
            run_measurement, "examples.drone.optitrack_step"),
        "Načrt vrnitve nad vzletišče – brez povezave": partial(
            run_measurement, "scripts.flight.horizontal_hold", "--launch-return"),
        "Načrt fizičnega obleta – brez povezave": partial(run_measurement, "scripts.flight.physical_orbit", "plan"),
        "Preveri oblet – na tleh": partial(run_measurement, "scripts.flight.physical_orbit", "preflight", "--physical"),
        "Posnemi video in poze za kalibracijo kamere – na tleh, brez vzleta": partial(
            run_measurement, "scripts.flight.physical_orbit", "record", "--physical"),
        "Primerjaj trajektorije zajema – brez povezave": compare_trajectories,
        "Simulirani oblet – primerjava strategij": simulate_orbit,
        "Preveri stanje Tella – na tleh": partial(run_measurement, "examples.capturing.check_drone_status"),
        "Zajemi serijo slik s Tellom – na tleh": partial(run_measurement, "examples.capturing.automate_capture"),
        "Nivo logiranja v terminalu": select_console_level,
    }, root)


if __name__ == "__main__":
    main()

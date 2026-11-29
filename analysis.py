"""Interactive entry point for offline capture analysis."""

from datetime import datetime
from functools import partial
from pathlib import Path

from drone_capture.ui._launcher import run_menu, run_python


ROOT = Path(__file__).resolve().parent


def replay_archive(root: Path) -> None:
    output = root / "data" / "orbit_replay" / f"replay_{datetime.now():%Y%m%d_%H%M%S_%f}"
    run_python(root, "scripts/replay_orbit.py", "--output", str(output))
    print(f"Rezultati predvajanja so v {output}")


def main(root: Path = ROOT) -> None:
    run_menu("Analiza zajema", {
        "Statistika zajema": "examples.capturing.capture_statistics",
        "Primerjava posnetkov": "examples.capturing.compare_captures",
        "Predvajaj arhivski zapis obleta": partial(replay_archive, root),
    }, root)


if __name__ == "__main__":
    main()

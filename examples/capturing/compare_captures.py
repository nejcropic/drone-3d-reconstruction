"""Interactive entry point for comparing two saved capture sessions."""

from pathlib import Path

from drone_capture.ui import run_comparison

ROOT = Path(__file__).resolve().parents[2]


def main():
    run_comparison(ROOT / "data" / "photos", ROOT / "data" / "analysis")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("Primerjava preklicana.")
    except Exception as exc:
        print(f"Napaka primerjave: {exc}")
        raise SystemExit(1)

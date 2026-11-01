"""Interactive entry point for analyzing one selected capture session."""

from pathlib import Path

from drone_capture.logging_config import configure_logging
from drone_capture.ui import run_statistics

PHOTO_DIR = Path(__file__).resolve().parents[2] / "data" / "photos"


def main():
    run_statistics(PHOTO_DIR)


if __name__ == "__main__":
    configure_logging()
    main()

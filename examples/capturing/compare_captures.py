"""Interactive entry point for comparing two saved capture sessions."""

import logging
from pathlib import Path

from drone_capture.ui import run_comparison
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[2]


def main():
    run_comparison(ROOT / "data" / "photos", ROOT / "data" / "analysis")


if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        logger.info("Primerjava preklicana.")
    except Exception as exc:
        logger.error("Napaka primerjave: %s", exc)
        raise SystemExit(1)

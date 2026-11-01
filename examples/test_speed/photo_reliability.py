"""Short, inline native JPEG reliability run on the ground; no SDK or flight."""

from datetime import datetime
import json
import logging
from pathlib import Path

from drone_capture.capture.reliability import (ensure_empty_output_dir, format_timeout_observations,
                                               run_photo_reliability_test,
                                               summarize_photo_reliability, write_failure_report)
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"
OUTPUT_ROOT = ROOT / "data" / "speed_tests"
COUNT = 15
QUALITY = "low"
INTERVAL_SECONDS = 1.0
TIMEOUT_SECONDS = 30.0


def main():
    output = OUTPUT_ROOT / f"photo_reliability_{datetime.now():%Y%m%d_%H%M%S_%f}"
    ensure_empty_output_dir(output)
    logger.info("Native JPEG low, inline zapis, ena seja, brez SDK statusa/videa/vzleta/premikov.")
    logger.info("Načrt: %s fotografij, najmanj %g s med začetki zahtev.", COUNT, INTERVAL_SECONDS)
    logger.info("Rezultati: %s", output)
    try:
        with drone_wifi(CONFIG):
            with TelloDriver(**load_drone_config(CONFIG)) as drone:
                summary = run_photo_reliability_test(
                    drone, output, count=COUNT, quality=QUALITY,
                    interval_seconds=INTERVAL_SECONDS, timeout=TIMEOUT_SECONDS,
                )
    except Exception as exc:
        failure = write_failure_report(output, exc, context={
            "test": "photo_reliability", "phase": "connection_or_setup",
            "successful_requests": 0, "planned_requests": COUNT,
            "quality": QUALITY, "interval_seconds": INTERVAL_SECONDS,
            "write_mode": "inline", "timeout_seconds": TIMEOUT_SECONDS,
        })
        summary = summarize_photo_reliability(
            output, [], planned=COUNT, quality=QUALITY,
            interval_seconds=INTERVAL_SECONDS, failure=failure,
        )

    logger.info("Uspešne zahteve: %s/%s", summary["successful_requests"], summary["planned_requests"])
    for label, key in (("Zahteva", "median_request_seconds"),
                       ("Do prvega fragmenta", "median_first_data_seconds"),
                       ("Prenos fragmentov", "median_data_transfer_seconds"),
                       ("Zapis na disk", "median_write_seconds")):
        value = summary[key]
        if value is not None:
            logger.info("%s: %.3f s", label, value)
        else:
            logger.info("%s: n/a", label)
    if summary["failure_kind"]:
        logger.error("Napaka [%s]: %s", summary["failure_kind"], summary["failure_message"])
        failure = json.loads((output / "failure.json").read_text(encoding="utf-8"))
        for observation in format_timeout_observations(failure):
            logger.warning("Opažanje: %s", observation)
        logger.info("Diagnostika: %s; delne meritve so ohranjene.", output / "failure.json")
    else:
        logger.info("Test končan; meritve in JPEG-i so v %s", output)


if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        logger.warning("Test prekinjen; že zapisane fotografije in meritve ostanejo.")

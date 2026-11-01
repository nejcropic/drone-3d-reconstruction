"""Compare pauses after JPEG completion; no flight, reconnect or automatic retry."""

from datetime import datetime
import json
import logging
from pathlib import Path

from drone_capture.capture.reliability import run_photo_cooldown_test, format_timeout_observations
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"
DELAYS = (0.5,)  # Isolated confirmation run; restore (0.5, 0.25, 0.0) for a sweep.
COUNT = 30


def main():
    output = ROOT / "data" / "speed_tests" / f"photo_cooldown_{datetime.now():%Y%m%d_%H%M%S_%f}"
    logger.info("JPEG low, inline, brez letenja. Ponovno vklopi dron pred testom.")
    logger.info("Do %s fotografij. Premori: %s s; ob prvi napaki konec, brez ponovitev.",
                COUNT * len(DELAYS), DELAYS)
    logger.info("Rezultati: %s", output)
    with drone_wifi(CONFIG):
        with TelloDriver(**load_drone_config(CONFIG)) as drone:
            summaries = run_photo_cooldown_test(drone, output, delays=DELAYS, count=COUNT)
    for index, summary in enumerate(summaries, 1):
        delay = summary["post_transfer_delay_seconds"]
        duration = summary["median_request_seconds"]
        label = f"{duration:.3f} s" if duration is not None else "n/a"
        logger.info("Premor %g s: %s/%s, zahteva %s.", delay, summary["successful_requests"], COUNT, label)
        if summary["failure_kind"]:
            failure_path = output / f"block_{index:02d}_delay_{delay:g}" / "failure.json"
            failure = json.loads(failure_path.read_text(encoding="utf-8"))
            logger.error("Napaka: %s; diagnostika: %s", summary["failure_kind"], failure_path)
            for observation in format_timeout_observations(failure):
                logger.warning("%s", observation)
    passed = [s["post_transfer_delay_seconds"] for s in summaries if not s["failure_kind"]]
    if passed:
        logger.info("Najmanjši premor v uspešno končanem bloku: %g s.", min(passed))
    logger.info("To ni dokaz odprave napake: vrstni red in starost seje vplivata na primerjavo.")
    logger.info("config.yaml ni spremenjen s testom; nastavitev: capture.post_transfer_delay_seconds.")


if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        logger.warning("Prekinjeno; delni rezultati ostanejo.")
    except Exception as exc:
        logger.error("Test ustavljen: %s. Po timeoutu ponovno vklopi dron.", exc)
        raise SystemExit(1)

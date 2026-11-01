"""Preveri SDK povezavo, baterijo in telemetrijo. Ne vzleti."""

import json
import logging
from pathlib import Path

from drone_capture.hardware.wifi import drone_wifi
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

CONFIG_PATH = Path(__file__).resolve().parents[2] / "config.yaml"


def main():
    config = load_drone_config(CONFIG_PATH)
    with drone_wifi(CONFIG_PATH):
        with TelloDriver(**config) as drone:
            snapshot = drone.status()
            logger.info("Baterija: %s%%", snapshot.get("battery_percent"))
            logger.debug("Telemetrijski snapshot: %s", json.dumps(snapshot, indent=2))



if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except KeyboardInterrupt:
        logger.warning("Prekinjeno; izveden je bil poskus pristanka, če se je let že začel.")
        raise SystemExit(130)
    except Exception as exc:
        logger.error("Napaka: %s", exc)
        raise SystemExit(1)

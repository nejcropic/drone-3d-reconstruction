"""Vzlet, dve sekundi RC=0, pristanek. Ta skripta dejansko vzleti."""

from pathlib import Path
import logging

from drone_capture.hardware.wifi import drone_wifi
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import RC, TelloDriver, validate_duration
from drone_capture.logging_config import configure_logging
from drone_capture.ui.sdk_recovery import recover_sdk_landing

logger = logging.getLogger(__name__)

CONFIG_PATH = Path(__file__).resolve().parents[2] / "config.yaml"
DURATION_SECONDS = 2.0
COMMAND = RC()  # SDK enote: desno, naprej, gor, zasuk v smeri ure


def main():
    config = load_drone_config(CONFIG_PATH)
    with drone_wifi(CONFIG_PATH):
        validate_duration(DURATION_SECONDS)
        driver = TelloDriver(**config)
        driver.check_rc(COMMAND)  # Preveri omejitve pred povezavo in vzletom.
        with driver as drone:
            with recover_sdk_landing(drone), drone.flight():
                drone.pulse(COMMAND, seconds=DURATION_SECONDS)
        logger.info("SDK je potrdil ukaz land.")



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

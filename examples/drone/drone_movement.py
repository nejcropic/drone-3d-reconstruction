"""Vzlet, kratki premiki po vodoravnih oseh, pristanek.

Dejanski let. OptiTrack zaženi ločeno pred tem primerom.
"""

from pathlib import Path
import logging

from drone_capture.hardware.wifi import drone_wifi
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import RC, TelloDriver, validate_duration
from drone_capture.logging_config import configure_logging
from drone_capture.ui.sdk_recovery import recover_sdk_landing

logger = logging.getLogger(__name__)

CONFIG_PATH = Path(__file__).resolve().parents[2] / "config.yaml"

MOVE_SECONDS = 0.5
PAUSE_SECONDS = 1.0
NEUTRAL = RC(lr=0, fb=0, ud=0, yaw=0)

PREMIK = 20
MOVEMENTS = (
    ("desno", RC(lr=PREMIK, fb=0, ud=0, yaw=0)),
    ("desno", RC(lr=PREMIK, fb=0, ud=0, yaw=0)),
    ("levo", RC(lr=-PREMIK, fb=0, ud=0, yaw=0)),
    ("levo", RC(lr=-PREMIK, fb=0, ud=0, yaw=0)),
    ("naprej", RC(lr=0, fb=PREMIK, ud=0, yaw=0)),
    ("naprej", RC(lr=0, fb=PREMIK, ud=0, yaw=0)),
    ("nazaj", RC(lr=0, fb=-PREMIK, ud=0, yaw=0)),
    ("nazaj", RC(lr=0, fb=-PREMIK, ud=0, yaw=0)),
)


def main():
    config = load_drone_config(CONFIG_PATH)
    validate_duration(MOVE_SECONDS)
    validate_duration(PAUSE_SECONDS)

    driver = TelloDriver(**config)
    driver.check_rc(NEUTRAL)
    for _, command in MOVEMENTS:
        driver.check_rc(command)

    logger.info(
        "Plan: desno, levo, naprej, nazaj; "
        "premiki %.1f s, nevtralni presledki %.1f s. "
        "OptiTrack ne vodi drona.",
        MOVE_SECONDS,
        PAUSE_SECONDS,
    )
    confirmation = input(
        "Preveri prostor, opazovalca in veljavno OptiTrack sledenje. "
        "Za dejanski vzlet vpiši VZLET: "
    )
    if confirmation.strip() != "VZLET":
        logger.info("Preklicano pred povezavo in vzletom.")
        return

    with drone_wifi(CONFIG_PATH):
        with driver as drone:
            with recover_sdk_landing(drone), drone.flight():
                logger.info("Začetni nevtralni RC.")
                drone.pulse(NEUTRAL, seconds=PAUSE_SECONDS)

                for name, command in MOVEMENTS:
                    logger.info("Začetek premika: %s.", name)
                    drone.pulse(command, seconds=MOVE_SECONDS)
                    logger.info("Konec premika: %s; nevtralni RC.", name)
                    drone.pulse(NEUTRAL, seconds=PAUSE_SECONDS)

                logger.info("Zaporedje končano; sledi pristanek.")

        logger.info(
            "SDK pristajalni postopek zaključen; "
            "fizično preveri tla in mirujoče motorje."
        )


if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except KeyboardInterrupt:
        logger.warning(
            "Prekinjeno; če se je let začel, "
            "je pristajalni kontekst poskusil pristati."
        )
        raise SystemExit(130)
    except Exception as exc:
        logger.error("Napaka: %s", exc)
        raise SystemExit(1)

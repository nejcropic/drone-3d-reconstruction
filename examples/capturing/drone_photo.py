"""Capture an original still JPEG via TelloPy, without takeoff or video decoding."""

from datetime import datetime
import logging
from pathlib import Path

from drone_capture.capture import save_photo
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = ROOT / "config.yaml"
OUTPUT_DIR = ROOT / "data" / "photos"
TRANSFER_TIMEOUT_SECONDS = 30.0


def main():
    config = load_drone_config(CONFIG_PATH)
    with drone_wifi(CONFIG_PATH):
        logger.info("Fotografiranje brez vzleta. Zapri druge Tello programe.")
        logger.info("photo_quality nastavlja JPEG na dronu; po prenosu ga ne spreminjamo.")
        with TelloDriver(**config) as drone:
            logger.info("Pritisni ENTER za povezavo in zajem originalne fotografije.")
            while input("ENTER = fotografija, Q + ENTER = konec: ").strip().lower() != "q":
                requested_at = datetime.now().astimezone()
                photo = drone.take_photo(timeout=TRANSFER_TIMEOUT_SECONDS)
                record = save_photo(photo, drone.photo_quality, OUTPUT_DIR, requested_at=requested_at)
                logger.info("Shranjeno: %s", OUTPUT_DIR / record.filename)
                logger.info("%s x %s | %s bytes | %.2f s", photo.width, photo.height,
                            len(photo.jpeg), photo.transfer_seconds)



if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        logger.info("Fotografiranje končano.")
    except Exception as exc:
        logger.error("Napaka fotografiranja: %s", exc)
        logger.error("Preveri Wi-Fi TELLO; zapri druge Tello programe in ponovno zaženi primer.")
        raise SystemExit(1)

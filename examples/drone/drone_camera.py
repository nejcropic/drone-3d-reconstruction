"""Tello camera preview and snapshots, without takeoff. S: save, Q/Esc: exit."""

from datetime import datetime
import logging
from pathlib import Path

import cv2

from drone_capture.hardware.wifi import drone_wifi
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.storage import save_bgr_image
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = ROOT / "config.yaml"
OUTPUT_DIR = ROOT / "data" / "camera"
WINDOW_NAME = "Tello camera | S: save | Q/Esc: exit"


def main():
    config = load_drone_config(CONFIG_PATH)
    with drone_wifi(CONFIG_PATH):
        last_shape = None
        try:
            with TelloDriver(**config) as drone:
                logger.info("Baterija: %s%%", drone.status()["battery_percent"])
                with drone.camera() as reader:
                    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
                    logger.info("Kamera brez vzleta. S = shrani sliko, Q/Esc = konec.")
                    while True:
                        frame = reader.frame
                        image = None
                        if frame is not None and frame.size:
                            # DJITelloPy decodes RGB; OpenCV display and writes expect BGR.
                            image = cv2.cvtColor(frame.copy(), cv2.COLOR_RGB2BGR)
                            if image.shape != last_shape:
                                last_shape = image.shape
                                logger.debug("Velikost sličice: %s x %s", image.shape[1], image.shape[0])
                            cv2.imshow(WINDOW_NAME, image)
                        key = cv2.waitKey(20) & 0xFF
                        if key in (ord('q'), ord('Q'), 27):
                            break
                        if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                            break
                        if key in (ord('s'), ord('S')) and image is not None:
                            OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
                            filename = OUTPUT_DIR / f"tello_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
                            save_bgr_image(filename, image)
                            logger.info("Shranjeno: %s", filename)
        finally:
            cv2.destroyAllWindows()



if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except KeyboardInterrupt:
        logger.info("Prikaz kamere prekinjen.")
        raise SystemExit(130)
    except Exception as exc:
        logger.error("Napaka kamere: %s", exc)
        logger.error("Preveri Wi-Fi TELLO in UDP 11111 ter zapri druge Tello programe.")
        raise SystemExit(1)

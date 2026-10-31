"""Tello camera preview and snapshots, without takeoff. S: save, Q/Esc: exit."""

from datetime import datetime
from pathlib import Path

import cv2

from drone_capture.hardware.wifi import drone_wifi
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver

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
                print(f"Baterija: {drone.status()['battery_percent']} %")
                with drone.camera() as reader:
                    cv2.namedWindow(WINDOW_NAME, cv2.WINDOW_AUTOSIZE)
                    print("Kamera brez vzleta. S = shrani sliko, Q/Esc = konec.")
                    while True:
                        frame = reader.frame
                        image = None
                        if frame is not None and frame.size:
                            # DJITelloPy decodes RGB; OpenCV display and writes expect BGR.
                            image = cv2.cvtColor(frame.copy(), cv2.COLOR_RGB2BGR)
                            if image.shape != last_shape:
                                last_shape = image.shape
                                print(f"Velikost sličice: {image.shape[1]} x {image.shape[0]}")
                            cv2.imshow(WINDOW_NAME, image)
                        key = cv2.waitKey(20) & 0xFF
                        if key in (ord('q'), ord('Q'), 27):
                            break
                        if cv2.getWindowProperty(WINDOW_NAME, cv2.WND_PROP_VISIBLE) < 1:
                            break
                        if key in (ord('s'), ord('S')) and image is not None:
                            OUTPUT_DIR.mkdir(parents=True, exist_ok=True)
                            filename = OUTPUT_DIR / f"tello_{datetime.now():%Y%m%d_%H%M%S_%f}.png"
                            if not cv2.imwrite(str(filename), image):
                                raise OSError(f"Slike ni bilo mogoče zapisati: {filename}")
                            print(f"Shranjeno: {filename}")
        finally:
            cv2.destroyAllWindows()



if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Prikaz kamere prekinjen.")
        raise SystemExit(130)
    except Exception as exc:
        print(f"Napaka kamere: {exc}")
        print("Preveri Wi-Fi TELLO in UDP 11111 ter zapri druge Tello programe.")
        raise SystemExit(1)

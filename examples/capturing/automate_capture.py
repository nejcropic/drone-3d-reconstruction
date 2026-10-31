"""Repeatable 10 high + 10 low ground capture; no takeoff or video preview."""

from datetime import datetime
from pathlib import Path

from drone_capture.automated_capture import capture_series
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi

ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = ROOT / "config.yaml"
OUTPUT_DIR = ROOT / "data" / "photos" / f"series_{datetime.now():%Y%m%d_%H%M%S}"
PHOTOS_PER_QUALITY = 10


def main():
    config = load_drone_config(CONFIG_PATH)
    with drone_wifi(CONFIG_PATH):
        print("Zajem na tleh: 10 high + 10 low. Dron ne bo vzletel.")
        with TelloDriver(**config) as drone:
            results = capture_series(drone, OUTPUT_DIR,
                                     qualities=("high", "low"),
                                     count=PHOTOS_PER_QUALITY)
    print(f"Shranjeno {len(results)} fotografij in metapodatki: {OUTPUT_DIR}")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("Serija prekinjena. Že shranjene fotografije in metapodatki ostanejo.")
    except Exception as exc:
        print(f"Napaka zajema: {exc}")
        print("Preveri Wi-Fi Tella; po timeoutu zaženi primer znova za novo sejo.")
        raise SystemExit(1)

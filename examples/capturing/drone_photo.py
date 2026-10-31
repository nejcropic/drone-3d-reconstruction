"""Capture an original still JPEG via TelloPy, without takeoff or video decoding."""

from datetime import datetime
from pathlib import Path

from drone_capture.capture import save_photo
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver

ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = ROOT / "config.yaml"
OUTPUT_DIR = ROOT / "data" / "photos"
TRANSFER_TIMEOUT_SECONDS = 30.0


def main():
    config = load_drone_config(CONFIG_PATH)
    with drone_wifi(CONFIG_PATH):
        print("Fotografiranje brez vzleta. Zapri druge Tello programe.")
        print("photo_quality nastavlja JPEG na dronu; po prenosu ga ne spreminjamo.")
        with TelloDriver(**config) as drone:
            print("Pritisni ENTER za povezavo in zajem originalne fotografije.")
            while input("ENTER = fotografija, Q + ENTER = konec: ").strip().lower() != "q":
                requested_at = datetime.now().astimezone()
                photo = drone.take_photo(timeout=TRANSFER_TIMEOUT_SECONDS)
                record = save_photo(photo, drone.photo_quality, OUTPUT_DIR, requested_at=requested_at)
                print(f"Shranjeno: {OUTPUT_DIR / record.filename}")
                print(f"{photo.width} x {photo.height} | {len(photo.jpeg):,} bytes | {photo.transfer_seconds:.2f} s")



if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("Fotografiranje končano.")
    except Exception as exc:
        print(f"Napaka fotografiranja: {exc}")
        print("Preveri Wi-Fi TELLO; zapri druge Tello programe in ponovno zaženi primer.")
        raise SystemExit(1)

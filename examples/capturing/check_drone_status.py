"""Preveri SDK povezavo, baterijo in telemetrijo. Ne vzleti."""

import json
from pathlib import Path

from drone_capture.hardware.wifi import drone_wifi
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver

CONFIG_PATH = Path(__file__).resolve().parents[2] / "config.yaml"


def main():
    config = load_drone_config(CONFIG_PATH)
    with drone_wifi(CONFIG_PATH):
        with TelloDriver(**config) as drone:
            print(json.dumps(drone.status(), indent=2))



if __name__ == "__main__":
    try:
        main()
    except KeyboardInterrupt:
        print("Prekinjeno; izveden je bil poskus pristanka, če se je let že začel.")
        raise SystemExit(130)
    except Exception as exc:
        print(f"Napaka: {exc}")
        raise SystemExit(1)

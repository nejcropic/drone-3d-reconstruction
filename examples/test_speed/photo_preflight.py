from datetime import datetime
import json
import logging
from pathlib import Path

from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"


def main():
    output = ROOT / "data" / "speed_tests" / f"photo_preflight_{datetime.now():%Y%m%d_%H%M%S_%f}"
    output.mkdir(parents=True, exist_ok=False)
    with drone_wifi(CONFIG):
        with TelloDriver(**load_drone_config(CONFIG)) as drone:
            snapshot = drone.photo_preflight_snapshot(timeout=5.0)
    path = output / "preflight.json"
    path.write_text(json.dumps(snapshot, indent=2, ensure_ascii=False, default=repr) + "\n",
                    encoding="utf-8")
    fields = snapshot.get("fields") or {}
    logger.info("Pasivni snapshot shranjen: %s; vzlet in fotografiranje nista bila izvedena. Telemetrija sveža=%s, baterija=%s%%, višina=%s cm.",
                path, snapshot.get("telemetry_fresh"), fields.get("battery_percentage"), fields.get("height"))
    logger.debug("Preflight snapshot: %s", json.dumps(snapshot, indent=2, ensure_ascii=False, default=repr))


if __name__ == "__main__":
    configure_logging()
    main()

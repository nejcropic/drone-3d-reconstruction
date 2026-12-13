"""Operator recovery inside the retained native and Wi-Fi contexts."""

import json
import logging
import time

logger = logging.getLogger(__name__)


def handle_retained_landing(drone, output):
    def save_snapshot():
        try:
            report = drone.native_landing_report()
            temporary = output / "flight.json.tmp"
            temporary.write_text(json.dumps(report, indent=2, ensure_ascii=False, default=repr), encoding="utf-8")
            temporary.replace(output / "flight.json")
        except Exception as exc:
            logger.error("Zapis diagnostike ni uspel: %s", exc)

    while drone.native_landing_pending:
        try:
            save_snapshot()
            command = input("Povezava ostaja odprta. LAND = ponovi pristanek; "
                            "PRISTAL = fizično na tleh in motorji mirujejo: ").strip()
            if command == "LAND":
                logger.warning("LAND poslan: %s; to ni potrditev pristanka.", drone.retry_native_land())
            elif command == "PRISTAL":
                # Include telemetry received during input before releasing the guard.
                save_snapshot()
                drone.confirm_native_landed()
            else:
                logger.error("Brez fizične potrditve povezave ne zapiram.")
        except (KeyboardInterrupt, EOFError):
            logger.error("Prekinitev ne dovoli zaključka. Fizično preveri dron. Poskusim LAND.")
            try:
                drone.retry_native_land()
                time.sleep(1)
            except (Exception, KeyboardInterrupt) as exc:
                logger.error("Ponovni poskus LAND je bil prekinjen: %s", exc)
        except Exception as exc:
            logger.error("Napaka pristajanja: %s. Povezavo ohranjam.", exc)

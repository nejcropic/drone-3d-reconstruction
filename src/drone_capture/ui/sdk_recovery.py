"""Manual recovery on the retained SDK transport; never auto-trigger emergency."""

import logging
import time

logger = logging.getLogger(__name__)


def handle_sdk_landing(drone):
    """Stay inside the drone and Wi-Fi contexts until physical confirmation."""
    while drone.sdk_landing_pending:
        try:
            command = input("SDK pristanek ni potrjen. LAND = ponovi pristanek; "
                            "RECONNECT = obnovi SDK komunikacijo; "
                            "EMERGENCY = takojšen izklop motorjev (dron pade!); "
                            "PRISTAL = fizično na tleh, motorji mirujejo: ").strip()
            if command == "LAND":
                drone.land()
            elif command == "RECONNECT":
                report = drone.reconnect()
                logger.warning("SDK komunikacija obnovljena (%s); pristanek še ni potrjen.", report)
            elif command == "EMERGENCY":
                drone.emergency_stop()
            elif command == "PRISTAL":
                drone.confirm_sdk_landed()
            else:
                logger.error("Brez fizične potrditve povezave ne zapiram.")
        except (KeyboardInterrupt, EOFError):
            logger.error("Povezava ostaja odprta. Fizično preveri dron.")
            time.sleep(0.2)
        except Exception as exc:
            logger.error("SDK recovery: %s. Povezavo ohranjam.", exc)

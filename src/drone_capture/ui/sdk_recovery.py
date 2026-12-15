"""Manual recovery on the retained SDK transport; never auto-trigger emergency."""

from contextlib import contextmanager
import logging
import time

logger = logging.getLogger(__name__)


@contextmanager
def recover_sdk_landing(drone):
    """Keep the caller's driver and Wi-Fi contexts alive after flight failure."""
    try:
        yield
    except BaseException as error:
        if drone.sdk_landing_pending:
            handle_sdk_landing(drone)
            error.preserve_drone_wifi = False
        raise


def handle_sdk_landing(drone, *, on_command=None):
    """Stay inside the drone and Wi-Fi contexts until physical confirmation."""
    while drone.sdk_landing_pending:
        try:
            command = input("SDK pristanek ni potrjen. LAND = ponovi pristanek; "
                            "RECONNECT = obnovi SDK komunikacijo; "
                            "EMERGENCY = takojšen izklop motorjev (dron pade!); "
                            "PRISTAL = fizično na tleh, motorji mirujejo: ").strip()
            try:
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
            finally:
                if on_command is not None and command in ("LAND", "RECONNECT", "EMERGENCY", "PRISTAL"):
                    on_command(command)
        except (KeyboardInterrupt, EOFError):
            logger.error("Povezava ostaja odprta. Fizično preveri dron.")
            try:
                time.sleep(0.2)
            except KeyboardInterrupt:
                continue
        except Exception as exc:
            logger.error("SDK recovery: %s. Povezavo ohranjam.", exc)

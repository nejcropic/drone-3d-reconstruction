"""Experimental guarded native takeoff, JPEG series and landing attempt."""

from datetime import datetime
import json
import logging
from pathlib import Path
import time

from drone_capture.capture.reliability import (
    prepare_photo_hover_output,
    run_photo_reliability_test,
    write_failure_report_safely,
)
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)


ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"
COUNT = 15
PHOTO_TIMEOUT_SECONDS = 6.0
MAX_FLIGHT_SECONDS = 90.0
TELEMETRY_TIMEOUT_SECONDS = 2.0
PHOTO_INTERVAL_SECONDS = 1.0
POST_TRANSFER_DELAY_SECONDS = 0.5


def save_json(path, value):
    path.write_text(json.dumps(value, indent=2, ensure_ascii=False, default=repr) + "\n",
                    encoding="utf-8")


def handle_retained_landing(drone, output):
    while drone.native_landing_pending:
        try:
            save_json(output / "flight.json", drone.native_landing_report())
        except Exception as exc:
            logger.error("Diagnostike pristanka ni mogoče zapisati; povezavo ohranjam: %s", exc)
        try:
            command = input("Povezava ostaja odprta. LAND = ponovi pristanek; "
                            "PRISTAL = fizično na tleh in motorji mirujejo: ").strip()
            if command == "LAND":
                logger.warning("LAND poslan: %s; to ni potrditev pristanka.",
                               drone.retry_native_land())
            elif command == "PRISTAL":
                drone.confirm_native_landed()
            else:
                logger.error("Brez fizične potrditve povezave ne zapiram.")
        except (KeyboardInterrupt, EOFError):
            logger.error("Prekinitev ne dovoli cleanup. Fizično preveri dron; poskusim LAND.")
            try:
                drone.retry_native_land()
            except Exception as exc:
                logger.error("Pošiljanje LAND ni uspelo: %s", exc)
            time.sleep(1)
        except Exception as exc:
            logger.error("Napaka pristajanja: %s; povezavo ohranjam.", exc)


def main():
    # Validate configuration and prepare all output before connecting or takeoff.
    settings = load_drone_config(CONFIG)
    output = ROOT / "data" / "speed_tests" / f"photo_hover_{datetime.now():%Y%m%d_%H%M%S_%f}"
    output, preflight_dir, capture_dir = prepare_photo_hover_output(output)
    save_json(output / "plan.json", {
        "test": "native_photo_hover", "count": COUNT, "quality": "low",
        "interval_seconds": PHOTO_INTERVAL_SECONDS,
        "post_transfer_delay_seconds": POST_TRANSFER_DELAY_SECONDS,
        "photo_timeout_seconds": PHOTO_TIMEOUT_SECONDS,
        "max_flight_seconds": MAX_FLIGHT_SECONDS,
        "telemetry_timeout_seconds": TELEMETRY_TIMEOUT_SECONDS,
        "write_mode": "inline", "minimum_battery_percent": settings["min_battery"],
    })
    logger.warning("DEJANSKI NATIVE VZLET: eksperimentalni laboratorijski foto preizkus.")
    logger.warning("Načrt: %d JPEG low, inline, pristanek po seriji; brez premikov/emergency.", COUNT)
    logger.warning("Zavarovan prostor, opazovalec in neodvisno obvladovanje morajo biti pripravljeni.")
    logger.error("Ob izgubi povezave pristanek ni zagotovljen; okvaro med letom obravnava watchdog.")
    logger.info("Rezultati: %s", output)
    failure = None
    complete_series = False
    with drone_wifi(CONFIG):
        with TelloDriver(**{**settings, "photo_quality": "low"}) as drone:
            preflight = drone.photo_preflight_snapshot()
            save_json(preflight_dir / "preflight.json", preflight)
            fields = preflight.get("fields") or {}
            logger.info("Preflight: telemetrija sveža=%s, baterija=%s%%, višina=%s.",
                        preflight.get("telemetry_fresh"), fields.get("battery_percentage"),
                        fields.get("height"))
            logger.debug("Preflight snapshot: %s", json.dumps(preflight, ensure_ascii=False))
            drone.set_photo_quality("low")
            logger.warning("Zahteva JPEG low je poslana pred vzletom; firmware uporabe ne potrdi.")
            logger.warning("Potrdi fizično: dron na tleh, motorji mirujejo, prostor zavarovan.")
            if input("Za en sam vzlet vpiši VZLET: ").strip() != "VZLET":
                logger.info("Preklicano pred vzletom.")
                return
            try:
                with drone.photo_hover(ground_confirmed=True, max_seconds=MAX_FLIGHT_SECONDS,
                                       telemetry_timeout=TELEMETRY_TIMEOUT_SECONDS):
                    logger.warning("Vzlet je potrjen; začenjam serijo JPEG low.")
                    summary = run_photo_reliability_test(
                        drone, capture_dir, count=COUNT, quality="low",
                        interval_seconds=PHOTO_INTERVAL_SECONDS,
                        post_transfer_delay_seconds=POST_TRANSFER_DELAY_SECONDS,
                        timeout=PHOTO_TIMEOUT_SECONDS, raise_on_failure=True,
                    )
                    save_json(output / "summary.json", summary)
                    logger.info("Uspešno shranjenih %s/%s fotografij.",
                                summary["successful_requests"], summary["planned_requests"])
                    complete_series = summary["successful_requests"] == COUNT
            except BaseException as exc:
                expected_landing_prompt = (
                    complete_series and drone.native_landing_pending
                    and str(exc).startswith("PRISTANEK NI POTRJEN")
                )
                if expected_landing_prompt:
                    logger.warning("Foto serija je zaključena; čakam fizično potrditev pristanka.")
                    try:
                        save_json(output / "landing_pending.json", {
                            "message": str(exc),
                            "diagnostics": getattr(exc, "diagnostics", None),
                        })
                    except Exception as report_error:
                        logger.error("Ne morem zapisati pristajalne diagnostike: %s", report_error)
                else:
                    failure = exc
                    logger.error("Foto/letni postopek se je prekinil: %s: %s", type(exc).__name__, exc)
                    write_failure_report_safely(capture_dir, exc, context={
                        "test": "native_photo_hover", "count": COUNT,
                        "quality": "low", "write_mode": "inline",
                        "photo_timeout_seconds": PHOTO_TIMEOUT_SECONDS,
                    })
            finally:
                if drone.native_landing_pending:
                    handle_retained_landing(drone, output)
                try:
                    save_json(output / "flight.json", drone.native_landing_report())
                except RuntimeError:
                    pass
    if failure is not None:
        raise SystemExit(1)
    logger.warning("Operater je fizično potrdil pristanek; preglej flight.json in rezultate.")


if __name__ == "__main__":
    configure_logging()
    main()

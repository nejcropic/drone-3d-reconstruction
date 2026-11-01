"""Secured-laboratory native hover/landing test. No photos, RC or emergency."""

from datetime import datetime
import json
import logging
from pathlib import Path
import time

from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"


def save_report(path, report):
    path.write_text(json.dumps(report, indent=2, ensure_ascii=False, default=repr), encoding="utf-8")


def handle_retained_landing(drone, output):
    # This runs INSIDE both drone and Wi-Fi contexts. Errors/EOF/second Ctrl+C
    # never authorize releasing the connection while the drone may be airborne.
    while drone.native_landing_pending:
        try:
            save_report(output / "flight.json", drone.native_landing_report())
        except Exception as exc:
            logger.error("Zapis diagnostike ni uspel: %s; povezavo ohranjam.", exc)
        try:
            command = input("Povezava ostaja odprta. LAND = ponovno pristajanje; "
                            "PRISTAL = fizično na tleh IN motorji mirujejo: ").strip()
            if command == "LAND":
                logger.warning("Poslano LAND: %s; to ni potrditev pristanka.", drone.retry_native_land())
            elif command == "PRISTAL":
                drone.confirm_native_landed()
            else:
                logger.error("Brez potrditve ne zapiram povezave.")
        except (KeyboardInterrupt, EOFError):
            logger.error("Prekinitev NE zapre povezave. Preveri dron; po potrebi uporabi dogovorjeno obvladovanje.")
            try:
                drone.retry_native_land()
            except Exception as exc:
                logger.error("Pošiljanje LAND ni uspelo: %s", exc)
            time.sleep(1)
        except Exception as exc:
            logger.error("Napaka: %s; povezavo ohranjam.", exc)


def main():
    settings = load_drone_config(CONFIG)
    output = ROOT / "data" / "speed_tests" / f"native_landing_{datetime.now():%Y%m%d_%H%M%S_%f}"
    output.mkdir(parents=True, exist_ok=False)
    save_report(output / "plan.json", {"test": "native_hover_landing", "hover_seconds": 2,
                                      "photos": False, "min_battery": settings["min_battery"]})
    logger.warning("DEJANSKI VZLET: laboratorij, en vzlet, 2 s lebdenja po umiritvi, nato LAND.")
    logger.warning("Brez fotografij in premikov. Native pristanek še NI strojno potrjen.")
    logger.warning("Zavarovan prostor in neodvisno obvladovanje morata biti pripravljena.")
    logger.error("Ctrl+C sproži poskus pristanka; popolna izguba zveze lahko prepreči pristanek.")
    logger.info("Rezultati: %s", output)
    with drone_wifi(CONFIG):
        with TelloDriver(**settings) as drone:
            preflight = drone.photo_preflight_snapshot()
            save_report(output / "preflight.json", preflight)
            fields = preflight.get("fields") or {}
            logger.info("Preflight: sveža telemetrija=%s, baterija=%s%%, višina=%s cm.",
                        preflight.get("telemetry_fresh"), fields.get("battery_percentage"), fields.get("height"))
            logger.debug("Preflight snapshot: %s", json.dumps(preflight, indent=2, ensure_ascii=False))
            logger.info("Potrdi: dron na tleh, motorji mirujejo, prostor zavarovan, obvladovanje pripravljeno.")
            if input("Za laboratorijski preizkus vpiši VZLET: ").strip() != "VZLET":
                logger.info("Preklicano pred vzletom.")
                return
            error = None
            try:
                with drone.laboratory_hover(ground_confirmed=True):
                    logger.warning("Kratko lebdenje zaključeno; pošiljam LAND.")
            except BaseException as exc:
                error = exc
                logger.error("Stanje preizkusa: %s: %s", type(exc).__name__, exc)
                try:
                    save_report(output / "error.json", {"type": type(exc).__name__,
                        "message": str(exc), "diagnostics": getattr(exc, "diagnostics", None)})
                except Exception as write_error:
                    logger.error("Napaka zapisa: %s", write_error)
            finally:
                handle_retained_landing(drone, output)
            if error is not None and not (output / "flight.json").exists():
                logger.error("Let ni bil potrjen; preglej error.json.")
    logger.warning("Operater je dovolil cleanup ali do vzleta ni prišlo. Pred foto letom preglejva flight.json.")


if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        logger.warning("Prekinjeno pred letom oziroma zunaj zadržanega pristajalnega postopka.")
    except Exception as exc:
        logger.error("Napaka: %s", exc)
        raise SystemExit(1)

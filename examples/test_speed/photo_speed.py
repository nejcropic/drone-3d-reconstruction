"""Run all native JPEG speed experiments on the ground in one session."""

from datetime import datetime
import logging
from pathlib import Path

from rich.console import Console
from rich.table import Table

from drone_capture.capture.speed import run_photo_speed_test
from drone_capture.capture.reliability import (ensure_empty_output_dir,
                                               format_timeout_observations,
                                               write_failure_report)
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"
# 8 combinations x 2 repeats x (3 measured + 1 warmup) = 64 photos.
# Keep the scene/light/position unchanged. A later run can use a new CONDITION.
QUALITIES = ("low", "high")
INTERVALS = (0.5,)
WRITE_MODES = ("inline", "background")
REPEATS = 2
COUNT = 30
CONDITION = "stejna_pozicija"
RUN_OUTPUT_DIR = None


def main():
    global RUN_OUTPUT_DIR
    output = ROOT / "data" / "speed_tests" / f"photo_{datetime.now():%Y%m%d_%H%M%S_%f}"
    RUN_OUTPUT_DIR = output
    ensure_empty_output_dir(output)
    console = Console()
    console.print("Native JPEG test na tleh, brez vzleta ali premikanja. Zapri druge Tello programe.")
    console.print("Pred začetkom znova vklopi Tello, če je zadnja seja uporabljala SDK/video.")
    console.print("64 fotografij; predvidoma nekaj minut. Ohrani isti prizor in položaj; zagotovi hlajenje.")
    console.print(f"Rezultati: {output}")
    with drone_wifi(CONFIG):
        with TelloDriver(**load_drone_config(CONFIG)) as drone:
            summary, recommendations = run_photo_speed_test(
                drone, output, qualities=QUALITIES, intervals=INTERVALS,
                write_modes=WRITE_MODES, repeats=REPEATS, count=COUNT, condition=CONDITION)
    table = Table(title="Hitrost: mediana čez ponovljene bloke (manj je bolje)")
    for column in ("JPEG", "Interval", "Zapis", "s/sliko", "Prvi paket s", "Prenos s", "Disk s", "Duplikati"):
        table.add_column(column)
    def value(number):
        return "n/a" if number is None else f"{number:.4f}"
    for row in summary:
        table.add_row(row["quality"], str(row["interval"]), row["write_mode"],
                      value(row["seconds_per_image"]), value(row["first_data_seconds"]),
                      value(row["data_transfer_seconds"]), value(row["write_seconds"]),
                      value(row["duplicate_packets"]))
    console.print(table)
    for quality, recommendation in recommendations.items():
        winner = next(row for row in summary if row["quality"] == quality)
        console.print(f"Najhitrejše izmerjeno za {quality}: {recommendation}; "
                      f"razpon blokov {winner['block_range']}. Majhne razlike so lahko šum.")
    console.print("Za trenutni JPEG low uporabi odsek low v recommended.yaml. config.yaml ni spremenjen.")
    console.print("Prvi paket vključuje ukaz/pripravo/prenos do prvega podatka; ni čas ekspozicije.")
    console.print("Duplikati niso odstotek izgubljenih paketov. Potrjevanje paketov je nespremenjeno.")
    console.print("Uspešno dekodiranje ne zagotavlja ostrine. Slike so shranjene za vizualni pregled.")
    console.print("Za Wi-Fi primerjavo ponovi celoten test z drugo postavitvijo in spremeni CONDITION.")


if __name__ == "__main__":
    configure_logging()
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        logger.warning("Test prekinjen; obstoječe datoteke ostanejo. Pred novo sejo znova vklopi Tello.")
    except Exception as exc:
        failure = write_failure_report(RUN_OUTPUT_DIR, exc, context={
            "test": "photo_speed", "phase": "connection_or_matrix",
            "partial_measurements_csv": (RUN_OUTPUT_DIR / "measurements.csv").is_file(),
        })
        logger.error("Test ustavljen [%s]: %s. Delne meritve ostanejo.", failure["failure_kind"], exc)
        for observation in format_timeout_observations(failure):
            logger.warning("Opažanje: %s", observation)
        raise SystemExit(1)

"""Compare pauses after JPEG completion; no flight, reconnect or automatic retry."""

from datetime import datetime
import json
from pathlib import Path

from drone_capture.capture.reliability import run_photo_cooldown_test, format_timeout_observations
from drone_capture.config import load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi

ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"
DELAYS = (0.5,)  # Isolated confirmation run; restore (0.5, 0.25, 0.0) for a sweep.
COUNT = 30


def main():
    output = ROOT / "data" / "speed_tests" / f"photo_cooldown_{datetime.now():%Y%m%d_%H%M%S_%f}"
    print("JPEG low, inline, brez letenja. Ponovno vklopi dron pred testom.")
    print(f"Do {COUNT * len(DELAYS)} fotografij. Premori: {DELAYS} s; ob prvi napaki konec, brez ponovitev.")
    print(f"Rezultati: {output}")
    with drone_wifi(CONFIG):
        with TelloDriver(**load_drone_config(CONFIG)) as drone:
            summaries = run_photo_cooldown_test(drone, output, delays=DELAYS, count=COUNT)
    for index, summary in enumerate(summaries, 1):
        delay = summary["post_transfer_delay_seconds"]
        duration = summary["median_request_seconds"]
        label = f"{duration:.3f} s" if duration is not None else "n/a"
        print(f"Premor {delay:g} s: {summary['successful_requests']}/{COUNT}, zahteva {label}.")
        if summary["failure_kind"]:
            failure_path = output / f"block_{index:02d}_delay_{delay:g}" / "failure.json"
            failure = json.loads(failure_path.read_text(encoding="utf-8"))
            print(f"Napaka: {summary['failure_kind']}; diagnostika: {failure_path}")
            for observation in format_timeout_observations(failure):
                print(observation)
    passed = [s["post_transfer_delay_seconds"] for s in summaries if not s["failure_kind"]]
    if passed:
        print(f"Najmanjši premor v uspešno končanem bloku: {min(passed):g} s.")
    print("To ni dokaz odprave napake: vrstni red in starost seje vplivata na primerjavo.")
    print("config.yaml ni spremenjen s testom; nastavitev: capture.post_transfer_delay_seconds.")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("Prekinjeno; delni rezultati ostanejo.")
    except Exception as exc:
        print(f"Test ustavljen: {exc}. Po timeoutu ponovno vklopi dron.")
        raise SystemExit(1)

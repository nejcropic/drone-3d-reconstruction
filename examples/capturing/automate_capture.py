"""Capture the configured photo or video-frame series without flight."""

from datetime import datetime
from pathlib import Path

from drone_capture.capture import BackgroundCapture
from drone_capture.config import load_capture_config, load_drone_config
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi

ROOT = Path(__file__).resolve().parents[2]
CONFIG_PATH = ROOT / "config.yaml"
OUTPUT_ROOT = ROOT / "data" / "photos"


def main():
    drone_config = load_drone_config(CONFIG_PATH)
    capture_config = load_capture_config(CONFIG_PATH)
    mode = capture_config["mode"]
    session_dir = OUTPUT_ROOT / f"series_{datetime.now():%Y%m%d_%H%M%S_%f}_{mode}"
    protocol = "native TelloPy" if mode == "photo" else "SDK video"
    print(f"Način: {mode} ({protocol}); ta seja ne bo vzletela ali premikala drona.")
    print("Pri menjavi photo/video_frame zapri program, izklopi/vklopi Tello in nato zaženi drug način.")
    with drone_wifi(CONFIG_PATH):
        with TelloDriver(**drone_config) as drone:
            with BackgroundCapture(
                drone, session_dir,
                mode=mode,
                photo_quality=drone_config["photo_quality"],
                count=capture_config["count"],
                write_mode=capture_config["write_mode"],
                post_transfer_delay_seconds=capture_config["post_transfer_delay_seconds"],
                interval_seconds=capture_config["interval_seconds"],
                warmup_seconds=capture_config["warmup_seconds"],
                readiness_timeout_seconds=capture_config["readiness_timeout_seconds"],
            ) as capture:
                results = capture.wait()
    print(f"Shranjeno {len(results)} posnetkov in capture_metadata.csv v {session_dir}")
    if results:
        if mode == "video_frame":
            print(f"Ogrevanje videotoka: {results[0].warmup_duration_seconds:.2f} s.")
        print(f"Zajem serije: {results[0].series_capture_duration_seconds:.2f} s.")


if __name__ == "__main__":
    try:
        main()
    except (KeyboardInterrupt, EOFError):
        print("Serija prekinjena. Že shranjeni posnetki in metapodatki ostanejo.")
    except Exception as exc:
        print(f"Napaka zajema: {exc}")
        print("Po timeoutu foto povezave ali menjavi protokola izklopi/vklopi Tello pred ponovnim poskusom.")
        raise SystemExit(1)

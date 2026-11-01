"""Time-limited passive NatNet recording with incremental CSV persistence."""

from datetime import datetime, timezone
import logging
from pathlib import Path
import time

from drone_capture.config import load_optitrack_config
from drone_capture.hardware.optitrack import OptiTrackDriver, OptiTrackTimeout
from drone_capture.logging_config import configure_logging
from drone_capture.storage.optitrack import (
    append_optitrack_measurement,
    open_optitrack_csv,
    write_optitrack_metadata,
)

logger = logging.getLogger(__name__)
ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"
RECORD_SECONDS = 30.0
WAIT_SLICE_SECONDS = 1.0


def main():
    settings = load_optitrack_config(CONFIG)
    output = ROOT / "data" / "optitrack" / f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
    output.mkdir(parents=True, exist_ok=False)
    metadata = {
        "started_at_utc": datetime.now(timezone.utc).isoformat(),
        "planned_duration_seconds": RECORD_SECONDS,
        "settings": settings,
        "coordinate_system": "Motive source axes; untransformed",
        "position_units": "metres",
        "quaternion_order": "qx,qy,qz,qw",
        "source_timestamp_semantics": "NatNet frame timestamp; not image exposure time",
        "csv": "measurements.csv",
        "hardware_validation": "not performed by this script invocation",
    }
    write_optitrack_metadata(output / "session.json", metadata)
    logger.info("NatNet snemanje %g s; mapa %s.", RECORD_SECONDS, output)
    last_state = None
    rows = 0
    start = time.monotonic()
    try:
        with OptiTrackDriver(**settings) as tracker:
            metadata.update(tracker.session_metadata)
            write_optitrack_metadata(output / "session.json", metadata)
            start = time.monotonic()
            deadline = start + RECORD_SECONDS
            with open_optitrack_csv(output / "measurements.csv") as (writer, stream):
                while time.monotonic() < deadline:
                    remaining = deadline - time.monotonic()
                    try:
                        snapshot = tracker.wait_for_new_measurement(
                            timeout=min(WAIT_SLICE_SECONDS, max(0.01, remaining)))
                    except OptiTrackTimeout as exc:
                        if exc.state != last_state:
                            logger.warning("NatNet stanje=%s; čakajo na nov okvir.", exc.state.value)
                            last_state = exc.state
                        continue
                    append_optitrack_measurement(writer, stream, snapshot.measurement, snapshot)
                    rows += 1
                    if snapshot.state != last_state:
                        log = logger.info if snapshot.state.value == "valid" else logger.warning
                        log("Sledenje: %s%s", snapshot.state.value,
                            (f" ({snapshot.measurement.invalid_reason})"
                             if snapshot.measurement.invalid_reason else ""))
                        last_state = snapshot.state
            metadata["recorded_measurements"] = rows
            metadata["recorded_duration_seconds"] = time.monotonic() - start
            metadata["ended_at_utc"] = datetime.now(timezone.utc).isoformat()
    except KeyboardInterrupt:
        metadata["interrupted"] = True
        logger.warning("Snemanje prekinjeno; že zapisane CSV vrstice ostanejo v mapi %s.", output)
    except Exception as exc:
        metadata["error"] = {"type": type(exc).__name__, "message": str(exc)}
        logger.exception("NatNet snemanje se je končalo z napako; delni CSV je ohranjen.")
        raise
    finally:
        metadata.setdefault("recorded_measurements", rows)
        metadata.setdefault("recorded_duration_seconds", time.monotonic() - start)
        metadata.setdefault("ended_at_utc", datetime.now(timezone.utc).isoformat())
        try:
            write_optitrack_metadata(output / "session.json", metadata)
        except Exception:
            logger.exception("Končnih metapodatkov seje ni bilo mogoče zapisati.")
    logger.info("Zapisano %d NatNet okvirjev: %s", rows, output / "measurements.csv")


if __name__ == "__main__":
    configure_logging()
    main()

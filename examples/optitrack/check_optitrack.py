"""Wait for and display one fresh, valid Motive rigid-body pose."""

import logging
from pathlib import Path
import time

from drone_capture.config import load_optitrack_config
from drone_capture.hardware.optitrack import OptiTrackDriver, OptiTrackTimeout
from drone_capture.logging_config import configure_logging

logger = logging.getLogger(__name__)
ROOT = Path(__file__).resolve().parents[2]
CONFIG = ROOT / "config.yaml"
VALID_POSE_TIMEOUT_SECONDS = 10.0


def main():
    settings = load_optitrack_config(CONFIG)
    with OptiTrackDriver(**settings) as tracker:
        deadline = time.monotonic() + VALID_POSE_TIMEOUT_SECONDS
        last_state = None
        while time.monotonic() < deadline:
            try:
                snapshot = tracker.wait_for_new_measurement(
                    timeout=max(0.01, deadline - time.monotonic()))
            except OptiTrackTimeout as exc:
                logger.error("NatNet čakanje se je izteklo: stanje=%s, starost=%s.",
                             exc.state.value,
                             (f"{exc.snapshot.age_seconds:.3f} s"
                              if exc.snapshot.age_seconds is not None else "neznana"))
                return
            if snapshot.state.value == "valid":
                m = snapshot.measurement
                logger.info("Veljavna poza RB %d, frame %d: (%.4f, %.4f, %.4f) m, "
                            "q(xyzw)=(%.5f, %.5f, %.5f, %.5f), starost %.1f ms.",
                            m.rigid_body_id, m.frame_number, m.x_m, m.y_m, m.z_m,
                            m.qx, m.qy, m.qz, m.qw, snapshot.age_seconds * 1000)
                return
            if snapshot.state != last_state:
                logger.warning("RB %d: stanje=%s, razlog=%s, starost=%s.",
                               settings["rigid_body_id"], snapshot.state.value,
                               snapshot.measurement.invalid_reason if snapshot.measurement else None,
                               (f"{snapshot.age_seconds:.3f} s"
                                if snapshot.age_seconds is not None else "ni podatkov"))
                last_state = snapshot.state
        logger.error("V %.1f s ni bilo veljavne sveže poze.", VALID_POSE_TIMEOUT_SECONDS)


if __name__ == "__main__":
    configure_logging()
    main()

"""Run and log a guarded SDK out-and-back test using live OptiTrack poses."""

import csv
from datetime import datetime
import logging
import math
from pathlib import Path
from time import monotonic, sleep

from drone_capture._optitrack_hold import _angle_delta, _PoseHold, _read_pose
from drone_capture.config import load_drone_config, load_optitrack_config
from drone_capture.hardware.optitrack import OptiTrackDriver
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging
from drone_capture.storage.optitrack import (
    OPTITRACK_FIELDS, optitrack_measurement_row, write_optitrack_metadata,
)


CONFIG = Path(__file__).resolve().parents[2] / "config.yaml"
logger = logging.getLogger(__name__)


def wait_for_stable_hover(tracker, record, deadline):
    initial = anchor = None
    while (now := monotonic()) < deadline:
        snapshot = tracker.latest_status
        now = monotonic()
        current = _read_pose(snapshot, now)
        if initial is None and current is not None:
            initial = anchor = current
        record("settling", snapshot, now, initial.position if initial else (None, None, None))
        if current is None or current.stream != initial.stream or current.body != initial.body:
            raise TimeoutError("Med umirjanjem ni sveže poze istega telesa in seje.")
        if (math.dist(current.position, initial.position) > 0.20
                or abs(_angle_delta(current.yaw, initial.yaw)) > 15):
            raise RuntimeError("Med umirjanjem je dron presegel mejo odmika ali zasuka.")
        if (math.dist(current.position, anchor.position) > 0.02
                or abs(_angle_delta(current.yaw, anchor.yaw)) > 3):
            anchor = current
        elif current.frame > anchor.frame and current.received - anchor.received >= 0.5:
            return snapshot, current, now, initial
        sleep(0.05)
    raise TimeoutError("Stabilno lebdenje ni bilo potrjeno v dveh sekundah.")


def fly_step(drone, tracker, record):
    if _read_pose(tracker.latest_status, monotonic()) is None:
        raise TimeoutError("Pred vzletom ni sveže veljavne poze OptiTrack.")

    with drone.flight():
        flight_start = monotonic()
        snapshot, start, now, initial = wait_for_stable_hover(tracker, record, flight_start + 2)
        x, y, z = start.position
        target = (x + 0.10, y, z)
        hold = _PoseHold(snapshot, rc_limit=10, target_position=target)
        deadline = flight_start + 8
        phase = "outbound"
        while now < deadline:
            record(phase, snapshot, now, target)
            current = _read_pose(snapshot, now)
            if current is None or current.stream != start.stream or current.body != start.body:
                raise TimeoutError("OptiTrack je izgubil svežo pozo istega telesa in seje.")
            if (math.dist(current.position, initial.position) > 0.20
                    or math.dist(current.position, start.position) > 0.20
                    or current.position[0] < x - 0.03
                    or abs(_angle_delta(current.yaw, start.yaw)) > 15):
                raise RuntimeError("Dron je presegel mejo odmika ali zasuka.")
            reached = math.dist(current.position, target) <= 0.02
            if phase == "return" and reached:
                record("returned", snapshot, now, target)
                print("Izhodišče doseženo. Sledi pristanek.", flush=True)
                return
            if phase == "outbound" and (reached or now >= deadline - 4):
                record("outbound_reached" if reached else "outbound_timeout", snapshot, now, target)
                phase = "return"
                target = start.position
                hold.set_target_position(target)
                record(phase, snapshot, now, target)
            command = hold.step(snapshot, now=now)
            try:
                drone.rc_sequence((command,))
            except BaseException:
                try:
                    record(phase, snapshot, now, target, command=command, dispatch="failed")
                except Exception:
                    logger.exception("Zapisa neuspelega ukaza RC ni bilo mogoče shraniti.")
                raise
            record(phase, snapshot, now, target, command=command, dispatch="completed")
            snapshot = tracker.latest_status
            now = monotonic()
        raise TimeoutError("Vrnitev ni bila potrjena v osmih sekundah.")


def main():
    configure_logging()
    with drone_wifi(CONFIG), OptiTrackDriver(**load_optitrack_config(CONFIG)) as tracker:
        with TelloDriver(**load_drone_config(CONFIG)) as drone:
            print(f"Baterija: {drone.status()['battery_percent']} %", flush=True)
            print("SDK preizkus: +10 cm po osi X v Motive, vrnitev na izhodišče in pristanek.")
            print("Preveri zavarovan prostor, položaj na tleh in možnost fizičnega obvladovanja.")
            if input("Za vzlet vpiši VZLET: ").strip() == "VZLET":
                output = CONFIG.parent / "data" / "optitrack_step" / (
                    f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
                )
                output.mkdir(parents=True, exist_ok=False)
                print(f"Meritve: {output}", flush=True)
                with (output / "flight.csv").open("x", encoding="utf-8", newline="") as stream:
                    writer = csv.DictWriter(stream, fieldnames=[
                        "phase", "control_monotonic_seconds", "x_ref", "y_ref", "z_ref",
                        *OPTITRACK_FIELDS, "rc_lr", "rc_fb", "rc_ud", "rc_yaw", "rc_dispatch",
                    ])
                    writer.writeheader()
                    stream.flush()

                    def record(phase, snapshot, now, target, *, command=None, dispatch=""):
                        row = (optitrack_measurement_row(snapshot.measurement, snapshot)
                               if snapshot.measurement is not None
                               else {"sample_state": snapshot.state.value})
                        if command is not None:
                            row.update(zip(("rc_lr", "rc_fb", "rc_ud", "rc_yaw"), command.channels))
                        writer.writerow(dict(row, phase=phase, control_monotonic_seconds=now,
                                             x_ref=target[0], y_ref=target[1], z_ref=target[2],
                                             rc_dispatch=dispatch))
                        stream.flush()

                    result_path = output / "result.json"
                    write_optitrack_metadata(result_path, {"outcome": "started"})
                    try:
                        fly_step(drone, tracker, record)
                    except BaseException as error:
                        try:
                            write_optitrack_metadata(result_path, {
                                "outcome": "failed",
                                "error_type": type(error).__name__,
                                "message": str(error),
                                "cleanup_notes": getattr(error, "__notes__", []),
                            })
                        except Exception:
                            logger.exception("Izida preizkusa ni bilo mogoče zapisati.")
                        raise
                    write_optitrack_metadata(result_path, {"outcome": "returned_sdk_landing_ack"})


if __name__ == "__main__":
    main()

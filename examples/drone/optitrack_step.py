"""Run and log a guarded SDK out-and-back test using live OptiTrack poses."""

import csv
from datetime import datetime
import logging
import math
import sys
from pathlib import Path
from time import monotonic, sleep

from drone_capture.flight.optitrack_hold import _DEFAULT_HORIZONTAL_RESPONSE, _continuous, _PoseHold, _read_pose
from drone_capture.config import load_drone_config, load_optitrack_config
from drone_capture.hardware.optitrack import OptiTrackDriver
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging
from drone_capture.storage.optitrack import (
    OPTITRACK_FIELDS, optitrack_measurement_row, write_optitrack_metadata,
)
from drone_capture.trajectory import _angle_delta
from drone_capture.ui.sdk_recovery import handle_sdk_landing
from examples.drone._optitrack_mapping import load_mapping


CONFIG = Path(__file__).resolve().parents[2] / "config.yaml"
logger = logging.getLogger(__name__)


def wait_for_stable_hover(tracker, record, deadline, preflight):
    initial = anchor = None
    previous = preflight
    while (now := monotonic()) < deadline:
        snapshot = tracker.latest_status
        now = monotonic()
        current = _read_pose(snapshot, now)
        if initial is None and current is not None:
            initial = anchor = current
        record("settling", snapshot, now, initial.position if initial else (None, None, None))
        if (current is None or initial is None or anchor is None
                or current.stream != previous.stream or current.body != previous.body
                or current.frame < previous.frame or current.received < previous.received):
            raise TimeoutError("Med umirjanjem ni sveže poze istega telesa in seje.")
        previous = current
        if (math.dist(current.position, initial.position) > 0.20
                or abs(_angle_delta(current.yaw, initial.yaw)) > 15):
            raise RuntimeError("Med umirjanjem je dron presegel mejo odmika ali zasuka.")
        if (math.dist(current.position, anchor.position) > 0.02
                or abs(_angle_delta(current.yaw, anchor.yaw)) > 3):
            anchor = current
        elif (current.frame > anchor.frame and current.received - anchor.received >= 0.5
              and monotonic() < deadline):
            return snapshot, current, now, initial
        sleep(0.05)
    raise TimeoutError("Stabilno lebdenje ni bilo potrjeno v dveh sekundah.")


def within_step_limits(current, previous, start, initial):
    return (_continuous(previous, current)
            and math.dist(current.position, initial.position) <= 0.20
            and math.dist(current.position, start.position) <= 0.20
            and current.position[0] >= start.position[0] - 0.03
            and abs(_angle_delta(current.yaw, start.yaw)) <= 15)


def check_preflight_pose(tracker, previous):
    current = _read_pose(tracker.latest_status, monotonic())
    if (current is None or current.stream != previous.stream or current.body != previous.body
            or current.frame <= previous.frame or current.received <= previous.received
            or not _continuous(previous, current)):
        raise TimeoutError("Pred vzletom ni nove zvezne poze istega telesa in seje.")


def fly_step(drone, tracker, record, *, emergency_requested=None,
             horizontal_response=_DEFAULT_HORIZONTAL_RESPONSE):
    preflight = _read_pose(tracker.latest_status, monotonic())
    if preflight is None:
        raise TimeoutError("Pred vzletom ni sveže veljavne poze OptiTrack.")

    with drone.flight(before_takeoff=lambda: check_preflight_pose(tracker, preflight)):
        flight_start = monotonic()
        def check_manual_stop():
            if emergency_requested is not None and emergency_requested():
                drone.emergency_stop()
                raise RuntimeError("Ročni EMERGENCY; fizično preveri dron.")

        def record_settling(*args):
            check_manual_stop()
            record(*args)

        snapshot, start, now, initial = wait_for_stable_hover(
            tracker, record_settling, flight_start + 2, preflight)
        x, y, z = start.position
        target = (x + 0.10, y, z)
        hold = _PoseHold(snapshot, rc_limit=10, target_position=target,
                         horizontal_response=horizontal_response)
        deadline = flight_start + 8
        phase = "outbound"
        outbound_reached = False
        previous = start

        def sample():
            nonlocal phase, target, snapshot, now, previous, outbound_reached
            check_manual_stop()
            snapshot = tracker.latest_status
            now = monotonic()
            if now >= deadline:
                raise TimeoutError("Vrnitev ni bila potrjena v osmih sekundah.")
            record(phase, snapshot, now, target)
            current = _read_pose(snapshot, monotonic())
            if (current is None or current.stream != start.stream or current.body != start.body
                    or (current != previous and (current.frame <= previous.frame
                                                or current.received <= previous.received))):
                raise TimeoutError("OptiTrack je izgubil svežo pozo istega telesa in seje.")
            if not within_step_limits(current, previous, start, initial):
                raise RuntimeError("Dron je presegel mejo odmika ali zasuka.")
            previous = current
            reached = math.dist(current.position, target) <= 0.02
            if phase == "return" and reached:
                record("returned", snapshot, now, target)
                return None
            if phase == "outbound" and (reached or monotonic() >= deadline - 4):
                outbound_reached = reached
                record("outbound_reached" if reached else "outbound_timeout", snapshot, now, target)
                phase = "return"
                target = start.position
                hold.set_target_position(target)
                record(phase, snapshot, now, target)
            dispatch_time = monotonic()
            if dispatch_time >= deadline or _read_pose(snapshot, dispatch_time) is None:
                raise TimeoutError("Pred ukazom RC je potekel čas leta ali veljavnost poze.")
            return hold.step(snapshot, now=dispatch_time)

        def dispatched(command, status):
            record(phase, snapshot, now, target, command=command, dispatch=status)

        drone.rc_feedback(sample, on_dispatch=dispatched)
    return outbound_reached


def _emergency_key_pressed():
    import msvcrt

    if not msvcrt.kbhit():
        return False
    key = msvcrt.getwch()
    if key in ("\x00", "\xe0"):
        msvcrt.getwch()
        return False
    return key in ("e", "E")


def main():
    configure_logging()
    try:
        horizontal_response = load_mapping(CONFIG)
    except (OSError, KeyError, TypeError, ValueError) as error:
        raise SystemExit(f"Preslikava OptiTrack ni pripravljena. {error}") from error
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
                        stop_requested = _emergency_key_pressed if sys.platform == "win32" else None
                        if stop_requested is not None:
                            print("E = ročni EMERGENCY med umirjanjem in RC vodenjem (dron pade!)", flush=True)
                        reached = fly_step(drone, tracker, record, emergency_requested=stop_requested,
                                           horizontal_response=horizontal_response)
                    except BaseException as error:
                        operator_confirmed = False
                        if drone.sdk_landing_pending:
                            handle_sdk_landing(drone)
                            operator_confirmed = True
                            error.preserve_drone_wifi = False
                        try:
                            write_optitrack_metadata(result_path, {
                                "outcome": "failed",
                                "operator_confirmed_landed": operator_confirmed,
                                "error_type": type(error).__name__,
                                "message": str(error),
                                "cleanup_notes": getattr(error, "__notes__", []),
                            })
                        except Exception:
                            logger.exception("Izida preizkusa ni bilo mogoče zapisati.")
                        raise
                    write_optitrack_metadata(result_path, {"outcome": "returned_sdk_landing_ack",
                                                           "outbound_reached": reached})
                    if not reached:
                        logger.warning("Vrnitev je uspela, vendar cilj +10 cm ni bil dosežen.")


if __name__ == "__main__":
    main()

"""Record one supervised SDK calibration pulse per flight."""

from datetime import datetime
from functools import partial
import json
import logging
from pathlib import Path
import sys
from time import monotonic, sleep

from drone_capture.flight.optitrack_hold import _read_pose
from drone_capture.config import load_drone_config, load_optitrack_config
from drone_capture.hardware.optitrack import OptiTrackDriver
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.logging_config import configure_logging
from drone_capture.models import RC
from drone_capture.storage.calibration import record_calibration
from drone_capture.storage.optitrack import write_optitrack_metadata
from drone_capture.trajectory import _angle_delta
from drone_capture.ui.sdk_recovery import recover_sdk_landing
from examples.drone._optitrack_mapping import (
    REPETITIONS, TRIAL_KEYS, fit_mapping, mapping_location, save_mapping,
)
from examples.drone.optitrack_step import (
    CONFIG, _emergency_key_pressed, check_preflight_pose, wait_for_stable_hover, within_step_limits,
)
from scripts.diagnostics.identify_dynamics import identify

logger = logging.getLogger(__name__)

# Keep one isolated pulse within the existing flight limits.
_PRE_TICKS = 16
_PULSE_TICKS = 8
_POST_TICKS = 28


def run_trial(drone, tracker, output, *, command: RC, ground_confirmed=False,
              emergency_requested=None, confirm_landing=None):
    """Run one isolated pulse with existing step guards and calibration recording.

    Call only with externally owned transports and an explicit ground confirmation.
    The live caller supplies the manual stop and physical landing callbacks.
    """
    if ground_confirmed is not True:
        raise ValueError("Explicit ground confirmation required.")
    if (not isinstance(command, RC) or sum(v != 0 for v in command.channels) != 1
            or max(map(abs, command.channels)) > 10):
        raise ValueError("One nonzero RC channel within the existing limit required.")
    drone.check_rc(command)
    output = Path(output)
    plan = dict(command=list(command.channels), pre_ticks=_PRE_TICKS,
                pulse_ticks=_PULSE_TICKS, post_ticks=_POST_TICKS, rate_hz=20)
    with record_calibration(tracker, output) as recorder:
        trial_path = output / "trial.json"
        write_optitrack_metadata(trial_path, dict(plan, outcome="started"))
        try:
            recorder.wait_until_ready()
            with recover_sdk_landing(drone):
                execute = (_execute if emergency_requested is None else
                           partial(_execute, emergency_requested=emergency_requested))
                execute(drone, tracker, recorder, command)
                if confirm_landing is not None:
                    confirm_landing()
        except BaseException as error:
            try:
                write_optitrack_metadata(trial_path, dict(plan, outcome="failed", error=str(error),
                                                          cleanup_notes=getattr(error, "__notes__", [])))
            except Exception as metadata_error:
                error.add_note(f"Trial metadata write failed: {metadata_error}")
            raise
        outcome = "operator_confirmed_landed" if confirm_landing is not None else "sdk_landing_ack"
        write_optitrack_metadata(trial_path, dict(plan, outcome=outcome))


def _execute(drone, tracker, recorder, command, *, emergency_requested=None):
    def check_operator():
        if emergency_requested is not None and emergency_requested():
            drone.emergency_stop()
            raise RuntimeError("Ročni EMERGENCY; fizično preveri dron.")

    def check_trial():
        check_operator()
        recorder.check_continuity()

    def read_current():
        check_trial()
        snapshot = tracker.latest_status
        current = _read_pose(snapshot, monotonic())
        if current is None:
            raise TimeoutError("No fresh valid OptiTrack pose.")
        return snapshot, current

    _, preflight = read_current()

    def before_takeoff():
        recorder.check_continuity()
        check_preflight_pose(tracker, preflight)

    with drone.flight(before_takeoff=before_takeoff):
        flight_start = monotonic()
        _, start, _, initial = wait_for_stable_hover(
            tracker, lambda *args: check_trial(), flight_start + 2, preflight)
        previous = start
        tick = 0

        def sample():
            nonlocal tick, previous
            snapshot, current = read_current()
            if (current.stream != start.stream or current.body != start.body
                    or current.frame < previous.frame or current.received < previous.received
                    or (current != previous and (current.frame == previous.frame
                                                or current.received == previous.received))):
                raise TimeoutError("OptiTrack stream or frame continuity changed.")
            if not within_step_limits(current, previous, start, initial):
                raise RuntimeError("Existing step displacement or yaw limit exceeded.")
            previous = current
            now = monotonic()
            if now >= flight_start + 8 or _read_pose(snapshot, now) is None:
                raise TimeoutError("Flight time or pose validity expired.")
            if tick >= _PRE_TICKS + _PULSE_TICKS + _POST_TICKS:
                return None
            active = _PRE_TICKS <= tick < _PRE_TICKS + _PULSE_TICKS
            # The existing step switches away from outbound motion by four seconds.
            if active and now >= flight_start + 4:
                raise TimeoutError("Outbound time limit exceeded.")
            tick += 1
            return command if active else RC()

        drone.rc_feedback(sample, on_dispatch_timed=recorder.on_dispatch)
        if tick != _PRE_TICKS + _PULSE_TICKS + _POST_TICKS:
            raise RuntimeError("Incomplete calibration sequence.")
        recorder.check_continuity()


def main():
    configure_logging()
    folder, identity = mapping_location(CONFIG)
    trials = []
    for path in sorted(folder.glob("session_*/fit.json")):
        trial = json.loads(path.read_text(encoding="utf-8"))
        if trial["identity"] == identity and trial["status"] == "candidate_only":
            trials.append(trial)

    pending = []
    for group, axis, sign in TRIAL_KEYS:
        completed = sum(trial["heading_group"] == group and trial["channel"] == axis
                        and trial["amplitude_rc"] * sign > 0 for trial in trials)
        if completed < REPETITIONS:
            pending.append((group, axis, sign, completed + 1))
    if not pending:
        save_mapping(folder / "mapping.json", identity, fit_mapping(trials))
        print(f"Preslikava je shranjena v {folder / 'mapping.json'}.")
        return

    group, axis, sign, attempt = pending[0]
    print(f"En impulz {axis.upper()} {sign * 10:+d} in pristanek. "
          f"Zasuk {group}/2, ponovitev {attempt}/{REPETITIONS}.")
    print("Pri zasuku 2 obrni nos za približno 90° glede na zasuk 1. "
          "V isti skupini ohrani isti zasuk.")
    print("Pred vzletom potrdi talno kalibracijo pri obeh zasukih, predhodni SDK hover "
          "s fizičnim pristankom, zavarovan prostor, opazovalca in neodvisno obvladovanje.")
    if input("Vpiši PRIPRAVLJENO za nadaljevanje: ").strip() != "PRIPRAVLJENO":
        return
    with drone_wifi(CONFIG), OptiTrackDriver(**load_optitrack_config(CONFIG)) as tracker:
        with TelloDriver(**load_drone_config(CONFIG)) as drone:
            print(f"Baterija: {drone.status()['battery_percent']} %")
            if input("Dron je na tleh, motorji mirujejo. Za vzlet vpiši VZLET: ").strip() != "VZLET":
                return
            pose = _read_pose(tracker.latest_status, monotonic())
            if pose is None:
                raise TimeoutError("Pred kalibracijo ni sveže veljavne poze OptiTrack.")
            check_heading(trials, group, pose.yaw)
            session = folder / f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
            stop = _emergency_key_pressed if sys.platform == "win32" else None
            if stop is not None:
                print("E = ročni EMERGENCY med umirjanjem in vodenjem (dron pade!)")
            run_trial(drone, tracker, session, command=RC(**{axis: sign * 10}),
                      ground_confirmed=True, emergency_requested=stop,
                      confirm_landing=lambda: confirm_physical_landing(drone))

    print(f"Meritve: {session}")
    try:
        fit = identify(session / "measurements.csv", session / "commands.csv", source_clock=True)
    except ValueError as error:
        fit = {"status": "review_required", "warnings": [str(error)]}
    fit.update(identity=identity, heading_group=group)
    if fit["status"] != "candidate_only":
        write_optitrack_metadata(session / "fit.json", fit)
        print("Meritev zahteva pregled. " + "; ".join(fit["warnings"]))
        return
    try:
        check_heading(trials, group, fit["heading_deg"])
        response = fit_mapping([*trials, fit])
    except ValueError as error:
        fit.update(status="review_required", warnings=[str(error)])
        write_optitrack_metadata(session / "fit.json", fit)
        print(f"Preslikava zahteva pregled. {error}")
        return
    write_optitrack_metadata(session / "fit.json", fit)
    if response is None:
        print(f"Sprejetih meritev: {len(trials) + 1}/{len(TRIAL_KEYS) * REPETITIONS}.")
    else:
        save_mapping(folder / "mapping.json", identity, response)
        print(f"Preslikava je shranjena v {folder / 'mapping.json'}.")


def check_heading(trials, group, heading):
    for trial in trials:
        separation = abs(_angle_delta(heading, trial["heading_deg"]))
        if trial["heading_group"] == group and separation > 15:
            raise ValueError("Zasuk odstopa za več kot 15° od meritev v tej skupini.")
        if trial["heading_group"] != group and not 60 <= separation <= 120:
            raise ValueError("Drugi zasuk mora biti približno 90° od prvega.")


def confirm_physical_landing(drone):
    while True:
        try:
            action = input("LAND = ponovi pristanek; PRISTAL = fizično na tleh, "
                           "motorji mirujejo: ").strip()
        except (KeyboardInterrupt, EOFError):
            logger.warning("Povezava ostaja odprta. Fizično preveri dron.")
            try:
                sleep(0.2)
            except KeyboardInterrupt:
                continue
            continue
        if action == "PRISTAL":
            return
        if action == "LAND":
            drone.land()


if __name__ == "__main__":
    main()

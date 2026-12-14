"""Experimental calibration trial core; deliberately no live flight entry point."""

from pathlib import Path
from time import monotonic

from drone_capture._optitrack_hold import _read_pose
from drone_capture.models import RC
from drone_capture.storage.calibration import record_calibration
from drone_capture.storage.optitrack import write_optitrack_metadata
from drone_capture.ui.sdk_recovery import recover_sdk_landing
from examples.drone.optitrack_step import check_preflight_pose, wait_for_stable_hover, within_step_limits


# Fixed short trial for offline verification. Do not extend existing flight limits.
_PRE_TICKS = 16
_PULSE_TICKS = 8
_POST_TICKS = 28


def run_trial(drone, tracker, output, *, command: RC, ground_confirmed=False):
    """Run one isolated pulse with existing step guards and calibration recording.

    Call only with externally owned transports and an explicit ground confirmation.
    Currently tested offline only: no supported live entry point until SDK landing
    recovery and laboratory preconditions have been validated.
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
                _execute(drone, tracker, recorder, command)
        except BaseException as error:
            try:
                write_optitrack_metadata(trial_path, dict(plan, outcome="failed", error=str(error),
                                                          cleanup_notes=getattr(error, "__notes__", [])))
            except Exception as metadata_error:
                error.add_note(f"Trial metadata write failed: {metadata_error}")
            raise
        write_optitrack_metadata(trial_path, dict(plan, outcome="sdk_landing_ack"))


def _execute(drone, tracker, recorder, command):
    def read_current():
        recorder.check_continuity()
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
            tracker, lambda *args: recorder.check_continuity(), flight_start + 2, preflight)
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

"""Supervised horizontal hold or experimental return above launch.

No yaw or altitude commands. Without --fly this module never connects.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import asdict, dataclass
from time import monotonic, sleep

from scripts.horizontal_hold_math import (
    BASELINE_S, HARD_RADIUS, HOLD_S, KD, KP, NOSE_AXIS, RC_LIMIT, Y_BOUNDS,
    HoldSettings, Velocity, check_volume, horizontal_rc, projected_touchdown_offset,
)

# Bound time without external steering, including the SDK acknowledgement wait.
TAKEOFF_TIMEOUT_S = 8.0
# Onboard attitude, velocity estimate, accelerometer and height per SDK state packet:
# compares commanded RC with actuation and the Tello's own drift estimate offline.
SDK_STATE_KEYS = ("pitch", "roll", "yaw", "vgx", "vgy", "vgz", "agx", "agy", "agz", "tof", "h", "baro")
SDK_STATE_MAX = 600  # about a minute of 10 Hz packets


@dataclass
class PoseGuard:
    """Check continuity within a phase, not across the blocking SDK takeoff."""

    ground: object
    continuous: object
    previous: object = None
    airborne: bool = False

    def accept(self, p, airborne):
        if p is None:
            raise RuntimeError("No fresh valid OptiTrack pose")
        if p.body != self.ground.body or p.stream != self.ground.stream:
            raise RuntimeError("OptiTrack body or stream changed")
        previous = self.previous if self.previous is not None else self.ground
        if p.frame < previous.frame or p.received < previous.received:
            raise RuntimeError("OptiTrack frame or time regressed")
        if self.airborne and not airborne:
            raise RuntimeError("Unexpected return to ground phase")
        if airborne and not self.airborne:
            # A separate guard follows the intermediate ascent samples.
            if self.previous is None or p.frame <= previous.frame or p.received <= previous.received:
                raise RuntimeError("No new pose after takeoff")
            yaw_change = abs((p.yaw - previous.yaw + 180) % 360 - 180)
            if yaw_change > 20:
                raise RuntimeError("Unexpected yaw change during takeoff")
        elif not self.continuous(previous, p):
            raise RuntimeError("OptiTrack pose discontinuity within phase")
        if airborne:
            check_volume(p.position, self.ground.position)
        self.previous = p
        self.airborne = airborne
        return p


def validate_mode(settings, baseline_only, launch_return, shadow_height):
    settings.duration(baseline_only)
    if launch_return and (baseline_only or settings.baseline_s or shadow_height is not None
                          or not settings.kp or not settings.kd):
        raise ValueError("Launch return requires immediate PD with positive gains, no baseline or shadow.")
    if shadow_height is not None and not Y_BOUNDS[0] < shadow_height < Y_BOUNDS[1]:
        raise ValueError("Shadow height must be inside the existing launch-relative bounds.")


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("--fly", action="store_true")
    parser.add_argument("--launch-return", action="store_true",
                        help="Immediately damp drift and return towards ground XZ after SDK takeoff.")
    parser.add_argument("--baseline-only", action="store_true")
    parser.add_argument("--kp", type=float, default=KP)
    parser.add_argument("--kd", type=float, default=KD)
    parser.add_argument("--rc-limit", type=int, default=RC_LIMIT)
    parser.add_argument("--baseline-s", type=float)
    parser.add_argument("--handoff-shadow-height-m", type=float,
                        help="Log a launch-relative candidate only; does not change RC commands.")
    args = parser.parse_args(argv)
    if args.baseline_s is None:
        args.baseline_s = 0.0 if args.launch_return else BASELINE_S
    try:
        settings = HoldSettings(args.kp, args.kd, args.rc_limit, args.baseline_s)
        validate_mode(settings, args.baseline_only, args.launch_return, args.handoff_shadow_height_m)
    except ValueError as exc:
        parser.error(str(exc))
    return args, settings


def main():
    args, settings = parse_args()
    print(f"Baseline {settings.baseline_s}s; horizontal PD {0 if args.baseline_only else HOLD_S}s; "
          f"Kp={settings.kp}, Kd={settings.kd}, RC cap {settings.rc_limit}.")
    if args.handoff_shadow_height_m is not None:
        print(f"Shadow diagnostic only, launch-relative height {args.handoff_shadow_height_m:g} m.")
    if args.launch_return:
        print("Experimental launch return: ground XZ, measured takeoff velocity, UD/yaw zero.")
        print("Requires verified LR/FB response, protected floor and independent recovery.")
    if not args.fly:
        print("Plan only; no hardware connection.")
        return
    live(args.baseline_only, settings, launch_return=args.launch_return,
         handoff_shadow_height_m=args.handoff_shadow_height_m)


def run_hold_control(drone, recorder, read_pose, telemetry, clock, anchor, settings,
                     baseline_only, summary, *, launch=None):
    """Run bounded horizontal feedback inside the caller's supervised SDK flight."""
    from drone_capture.models import RC

    reference = tuple(anchor.position)
    velocity = Velocity()
    if launch is not None:
        if baseline_only or settings.baseline_s != 0:
            raise ValueError("Launch return requires immediate feedback without a neutral phase")
        state, velocity = launch
        if velocity.stamp is None or velocity.last is None:
            raise RuntimeError("Launch return requires initialized velocity")
        if (anchor.received != velocity.stamp or tuple(anchor.position) != state.airborne_xyz_m
                or velocity.last != (anchor.position[0], anchor.position[2])
                or velocity.value != (state.velocity_xyz_m_s[0], state.velocity_xyz_m_s[2])):
            raise RuntimeError("Launch return requires a coherent airborne anchor")
        # Only XZ is regulated. Preserve the observed airborne Y and yaw bounds.
        reference = (state.reference_xyz_m[0], anchor.position[1], state.reference_xyz_m[2])
        ground_y = anchor.position[1] - state.relative_height_m
    summary["reference_xyz_m"] = reference
    summary["reference_yaw_deg"] = anchor.yaw
    start = clock()
    summary["control_started_at"] = start
    duration = settings.duration(baseline_only)
    deadline = start + duration + 0.3
    if "takeoff_authorized_at" in summary:
        deadline = min(deadline, summary["takeoff_authorized_at"] + TAKEOFF_TIMEOUT_S + duration)

    def sample():
        p = read_pose(True)
        if not telemetry().fresh:
            raise RuntimeError("SDK telemetry stale")
        if abs((p.yaw - anchor.yaw + 180) % 360 - 180) > 15:
            raise RuntimeError("Yaw drift exceeded laboratory bound")
        if abs(p.position[1] - anchor.position[1]) > 0.20:
            raise RuntimeError("Altitude drift exceeded laboratory bound")
        elapsed = clock() - start
        xz = p.position[0], p.position[2]
        error = reference[0] - xz[0], reference[2] - xz[1]
        v = velocity.update(xz, p.received)
        if elapsed >= duration or len(summary["samples"]) >= math.ceil(duration * 20):
            return None
        if launch is not None:
            if not summary["samples"] and not 0 <= p.received - anchor.received <= 0.05:
                raise RuntimeError("Launch velocity no longer current")
            # Request LAND while the extrapolated touchdown point is still inside the radius.
            projected = projected_touchdown_offset((-error[0], -error[1]), v, p.position[1] - ground_y)
            if projected >= HARD_RADIUS:
                summary["projected_offset_m"] = projected
                raise RuntimeError("Projected drift reaches horizontal laboratory boundary")
        active = settings.active(elapsed, baseline_only)
        lr, fb = horizontal_rc(error, v, p.yaw, settings) if active else (0, 0)
        summary["samples"].append(dict(t=elapsed, phase="pd" if active else "baseline",
            xyz=p.position, yaw=p.yaw, received=p.received, frame=p.frame,
            error_xz=error, velocity_xz=v, lr=lr, fb=fb))
        return RC(lr=lr, fb=fb)

    drone.rc_feedback(sample, on_dispatch_timed=recorder.on_dispatch, flight_deadline=deadline)


def live(baseline_only, settings=HoldSettings(), *, handoff_shadow_height_m=None, launch_return=False):
    from datetime import datetime
    from pathlib import Path
    import logging
    import sys

    from drone_capture._optitrack_hold import _continuous, _read_pose
    from drone_capture.config import load_drone_config, load_optitrack_config
    from drone_capture.hardware.optitrack import OptiTrackDriver
    from drone_capture.hardware.tello import TelloDriver
    from drone_capture.hardware.wifi import drone_wifi
    from drone_capture.logging_config import configure_logging
    from drone_capture.storage.calibration import record_calibration
    from drone_capture.storage.optitrack import write_optitrack_metadata
    from drone_capture.trajectory import _angle_delta
    from drone_capture.ui.sdk_recovery import handle_sdk_landing
    from scripts.physical_orbit import check_operator
    from scripts.launch_handoff import LaunchHandoff

    validate_mode(settings, baseline_only, launch_return, handoff_shadow_height_m)
    if sys.platform != "win32":
        raise RuntimeError("Windows operator controls required")
    root = Path(__file__).resolve().parents[1]
    config = root / "config.yaml"
    dc, opt = load_drone_config(config), load_optitrack_config(config)
    configure_logging()
    output = root / "data" / "horizontal_hold" / f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
    summary = dict(nose_axis=NOSE_AXIS, rc_limit=settings.rc_limit, kp=settings.kp, kd=settings.kd,
                   baseline_s=settings.baseline_s, hold_s=0 if baseline_only else HOLD_S,
                   launch_return=launch_return, lr_calibrated=False, outcome="started", samples=[],
                   operator_confirmed_landed=False)
    with drone_wifi(config), OptiTrackDriver(**opt) as tracker, TelloDriver(**dc, rc_limit=settings.rc_limit) as drone:
        battery = drone.status()["battery_percent"]
        logging.getLogger("djitellopy").setLevel(logging.WARNING)
        if battery < dc["min_battery"]:
            raise RuntimeError("Battery below configured minimum")
        print(f"Battery {battery}%. Inspect drone, stopped motors and prior landing. No elevated surfaces.")
        print("Confirm protected empty floor, clear ceiling and landing reserve beyond observed 1.48 m drift,"
              " observer and independent containment. Space/Esc = LAND, E = motor cutoff (fall!).")
        if not baseline_only:
            print(f"Confirm body {opt['rigid_body_id']}, -Z nose, +Y up, LR/FB both signs and braking verified.")
        if input("Confirm all conditions and authorization for ONE trial with VZLET: ").strip() != "VZLET":
            return

        def convert(snapshot, now):
            return _read_pose(snapshot, now, nose_axis=NOSE_AXIS)

        ground = convert(tracker.latest_status, monotonic())
        if ground is None or ground.body != opt["rigid_body_id"]:
            raise RuntimeError("No valid configured ground pose")
        summary.update(ground_xyz_m=ground.position, battery_before=battery, body=ground.body, stream=ground.stream)
        guard = PoseGuard(ground, _continuous)
        ascent = PoseGuard(ground, _continuous)
        handoff = (LaunchHandoff(ground, height_m=handoff_shadow_height_m, settings=settings)
                   if launch_return or handoff_shadow_height_m is not None else None)
        if handoff_shadow_height_m is not None:
            summary["handoff_shadow"] = {"status": "not_reached", "dispatched": False,
                                         "height_m": handoff_shadow_height_m}

        sdk_state = summary["sdk_state"] = []
        last_state = [None]

        def telemetry():
            status = drone.telemetry_status()
            if status.battery_percent is not None and status.battery_percent < dc["min_battery"]:
                raise RuntimeError("Low battery")
            if status.state is not None and status.state is not last_state[0] and len(sdk_state) < SDK_STATE_MAX:
                # Poll time is an upper bound on packet arrival.
                last_state[0] = status.state
                sdk_state.append(dict(polled=monotonic(), **{k: status.state.get(k) for k in SDK_STATE_KEYS}))
            return status

        with record_calibration(tracker, output, max_commands=200,
                                on_pose=handoff.observe if handoff is not None else None) as recorder:
            def read_pose(airborne, validator=guard):
                check_operator(drone)
                recorder.check_continuity()
                if launch_return:
                    handoff.check_path()
                return validator.accept(convert(tracker.latest_status, monotonic()), airborne)

            def before_takeoff():
                deadline = monotonic() + 0.5
                while True:
                    p = read_pose(False)
                    if monotonic() >= deadline:
                        raise RuntimeError("SDK telemetry not fresh")
                    if telemetry().fresh and p.frame > ground.frame and p.received > ground.received:
                        break
                    sleep(0.025)
                if math.dist(p.position, ground.position) > 0.02 or abs(_angle_delta(p.yaw, ground.yaw)) > 3:
                    raise RuntimeError("Ground pose changed; repeat preflight")
                summary["takeoff_authorized_at"] = monotonic()
                if handoff is not None:
                    handoff.begin_takeoff(summary["takeoff_authorized_at"])

            def during_takeoff():
                p = read_pose(False, ascent)
                if not telemetry().fresh:
                    raise RuntimeError("SDK telemetry stale during takeoff")
                if monotonic() - summary["takeoff_authorized_at"] >= TAKEOFF_TIMEOUT_S:
                    raise TimeoutError("Takeoff supervision deadline reached")
                check_volume(p.position, ground.position, ascending=True)
                if abs(_angle_delta(p.yaw, ground.yaw)) > 20:
                    raise RuntimeError("Unexpected yaw change during takeoff")
                if launch_return:
                    # The SDK ACK can lag the end of the climb by seconds of unsteered drift.
                    projected = handoff.projected_offset(monotonic())
                    if projected is not None and projected >= HARD_RADIUS:
                        summary["projected_offset_m"] = projected
                        raise RuntimeError("Projected takeoff drift reaches horizontal laboratory boundary")

            def control():
                summary["takeoff_returned_at"] = monotonic()
                launch = None
                if launch_return:
                    anchor, launch = handoff.prepare_control(monotonic, convert)
                    guard.accept(anchor, True)
                    summary["handoff"] = asdict(launch[0])
                else:
                    anchor = read_pose(True)
                    if handoff is not None:
                        shadow = summary["handoff_shadow"]
                        shadow["evaluated_at"] = monotonic()
                        try:
                            _, (state, _) = handoff.prepare_control(monotonic, convert)
                            shadow.update(asdict(state), status="available")
                        except (RuntimeError, ValueError) as error:
                            shadow.update(status="unavailable", error=str(error))
                summary["airborne_anchor_received_at"] = anchor.received
                summary["airborne_height_m"] = anchor.position[1] - ground.position[1]
                summary["airborne_offset_m"] = math.hypot(anchor.position[0] - ground.position[0],
                                                          anchor.position[2] - ground.position[2])
                run_hold_control(drone, recorder, read_pose, telemetry, monotonic,
                                 anchor, settings, baseline_only, summary, launch=launch)

            try:
                recorder.wait_until_ready()
                try:
                    with drone.flight(before_takeoff=before_takeoff, during_takeoff=during_takeoff,
                                      require_landing_confirmation=True):
                        try:
                            control()
                        finally:
                            summary["control_ended_at"] = monotonic()
                finally:
                    if drone.sdk_landing_pending:
                        primary = sys.exception()
                        summary["recovery_started_at"] = monotonic()
                        handle_sdk_landing(drone)
                        summary.update(operator_confirmed_landed=True, landing_confirmed_at=monotonic())
                        if primary is not None:
                            primary.preserve_drone_wifi = False
                summary["outcome"] = "operator_confirmed_landed"
            except BaseException as exc:
                summary.update(outcome="failed", error=str(exc), cleanup_notes=getattr(exc, "__notes__", []))
                raise
            finally:
                for phase in ("baseline", "pd"):
                    samples = [s for s in summary["samples"] if s["phase"] == phase]
                    errors = [math.hypot(*s["error_xz"]) for s in samples]
                    if errors:
                        summary[phase] = dict(count=len(errors), rms_m=math.sqrt(sum(e*e for e in errors)/len(errors)),
                                              max_m=max(errors), first_m=errors[0], final_m=errors[-1],
                                              saturation_fraction=sum(max(abs(s["lr"]), abs(s["fb"])) >= settings.rc_limit
                                                                      for s in samples) / len(samples))
                primary = sys.exception()
                try:
                    write_optitrack_metadata(output / "trial.json", summary)
                except Exception as error:
                    if primary is None:
                        raise
                    primary.add_note(f"Could not save trial metadata: {error}")
                print(f"Recording: {output}")


if __name__ == "__main__":
    main()

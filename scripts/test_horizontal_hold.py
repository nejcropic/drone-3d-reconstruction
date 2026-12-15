"""Short, supervised native-hover versus experimental horizontal PD test.

No translation reference, yaw or altitude commands. Run on Windows only for
hardware; without --fly this module never connects. LR gain is not calibrated.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import asdict, dataclass

from scripts.horizontal_hold_math import (
    BASELINE_S, HARD_RADIUS, HOLD_S, KD, KP, NOSE_AXIS, RC_LIMIT, Y_BOUNDS,
    HoldSettings, Velocity, check_volume, horizontal_rc,
)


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
            # The pose recorder still supervises tracking through takeoff.
            # This callback was not running during the blocking SDK call.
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


def parse_args(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--fly", action="store_true")
    parser.add_argument("--baseline-only", action="store_true")
    parser.add_argument("--kp", type=float, default=KP)
    parser.add_argument("--kd", type=float, default=KD)
    parser.add_argument("--rc-limit", type=int, default=RC_LIMIT)
    parser.add_argument("--baseline-s", type=float, default=BASELINE_S)
    parser.add_argument("--handoff-shadow-height-m", type=float,
                        help="Log a launch-relative candidate only; does not change RC commands.")
    args = parser.parse_args(argv)
    try:
        settings = HoldSettings(args.kp, args.kd, args.rc_limit, args.baseline_s)
        settings.duration(args.baseline_only)
        if args.handoff_shadow_height_m is not None and not Y_BOUNDS[0] < args.handoff_shadow_height_m < Y_BOUNDS[1]:
            raise ValueError("Shadow height must be inside the existing launch-relative bounds.")
    except ValueError as exc:
        parser.error(str(exc))
    return args, settings


def main():
    args, settings = parse_args()
    print(f"Baseline {settings.baseline_s}s; horizontal PD {0 if args.baseline_only else HOLD_S}s; "
          f"Kp={settings.kp}, Kd={settings.kd}, RC cap {settings.rc_limit}.")
    if args.handoff_shadow_height_m is not None:
        print(f"Shadow diagnostic only, launch-relative height {args.handoff_shadow_height_m:g} m.")
    if not args.fly:
        print("Plan only; no hardware connection.")
        return
    live(args.baseline_only, settings, handoff_shadow_height_m=args.handoff_shadow_height_m)


def run_hold_control(drone, recorder, read_pose, telemetry, clock, anchor, settings,
                     baseline_only, summary, *, launch=None):
    """Shared RC callback. The launch-relative candidate is exercised offline only.

    Callers own the flight context, pose guard, operator and battery checks,
    and landing/recovery. The physical entry point uses launch=None.
    """
    from drone_capture.models import RC

    reference = tuple(anchor.position)
    velocity = Velocity()
    if launch is not None:
        if baseline_only or settings.baseline_s != 0:
            raise ValueError("Launch return requires immediate feedback without a neutral phase")
        state, velocity = launch
        if velocity.stamp is None or velocity.last is None:
            raise RuntimeError("Launch return requires initialized velocity")
        if (abs(anchor.received - velocity.stamp) > 0.05
                or math.dist(anchor.position, state.airborne_xyz_m) > 0.15):
            raise RuntimeError("Launch return requires a coherent airborne anchor")
        # Only XZ is regulated. Preserve the observed airborne Y and yaw bounds.
        reference = (state.reference_xyz_m[0], anchor.position[1], state.reference_xyz_m[2])
    summary["reference_xyz_m"] = reference
    summary["reference_yaw_deg"] = anchor.yaw
    start = clock()
    summary["control_started_at"] = start
    duration = settings.duration(baseline_only)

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
        if elapsed >= duration:
            return None
        active = settings.active(elapsed, baseline_only)
        lr, fb = horizontal_rc(error, v, p.yaw, settings) if active else (0, 0)
        summary["samples"].append(dict(t=elapsed, phase="pd" if active else "baseline",
            xyz=p.position, yaw=p.yaw, error_xz=error, velocity_xz=v, lr=lr, fb=fb))
        return RC(lr=lr, fb=fb)

    drone.rc_feedback(sample, on_dispatch_timed=recorder.on_dispatch,
                      flight_deadline=start + duration + 0.3)


def live(baseline_only, settings=HoldSettings(), *, handoff_shadow_height_m=None):
    from datetime import datetime
    from pathlib import Path
    import logging
    import sys
    from time import monotonic, sleep

    from drone_capture._optitrack_hold import _continuous, _read_pose
    from drone_capture.config import load_drone_config, load_optitrack_config
    from drone_capture.hardware.optitrack import OptiTrackDriver
    from drone_capture.hardware.tello import TelloDriver
    from drone_capture.hardware.wifi import drone_wifi
    from drone_capture.logging_config import configure_logging
    from drone_capture.storage.calibration import record_calibration
    from drone_capture.storage.optitrack import write_optitrack_metadata
    from drone_capture.trajectory import _angle_delta
    from drone_capture.ui.sdk_recovery import recover_sdk_landing
    from examples.drone.optitrack_calibration import confirm_physical_landing
    from scripts.physical_orbit import check_operator
    from scripts.launch_handoff import LaunchHandoff

    if sys.platform != "win32":
        raise RuntimeError("Windows operator controls required")
    root = Path(__file__).resolve().parents[1]
    config = root / "config.yaml"
    dc, opt = load_drone_config(config), load_optitrack_config(config)
    configure_logging()
    logging.getLogger("djitellopy").setLevel(logging.WARNING)
    output = root / "data" / "horizontal_hold" / f"session_{datetime.now():%Y%m%d_%H%M%S_%f}"
    summary = dict(nose_axis=NOSE_AXIS, rc_limit=settings.rc_limit, kp=settings.kp, kd=settings.kd,
                   baseline_s=settings.baseline_s, hold_s=0 if baseline_only else HOLD_S,
                   lr_calibrated=False, outcome="started", samples=[])
    with drone_wifi(config), OptiTrackDriver(**opt) as tracker, TelloDriver(**dc, rc_limit=settings.rc_limit) as drone:
        battery = drone.status()["battery_percent"]
        if battery < dc["min_battery"]:
            raise RuntimeError("Battery below configured minimum")
        print(f"Battery {battery}%. Inspect drone and confirm prior landing was safe.")
        print("Use a protected, empty area with at least 1 m clear radius, safe landing surface, observer and independent recovery. Space/Esc requests LAND.")
        if input("Confirm conditions; type VZLET for ONE trial: ").strip() != "VZLET":
            return
        ground = _read_pose(tracker.latest_status, monotonic(), nose_axis=NOSE_AXIS)
        if ground is None or ground.body != opt["rigid_body_id"]:
            raise RuntimeError("No valid configured ground pose")
        summary["ground_xyz_m"] = ground.position
        authorized = False
        guard = PoseGuard(ground, _continuous)
        handoff = (LaunchHandoff(ground, height_m=handoff_shadow_height_m, settings=settings)
                   if handoff_shadow_height_m is not None else None)
        if handoff is not None:
            summary["handoff_shadow"] = {"status": "not_reached", "dispatched": False,
                                         "height_m": handoff_shadow_height_m}
        def telemetry():
            status = drone.telemetry_status()
            if status.battery_percent is not None and status.battery_percent < dc["min_battery"]:
                raise RuntimeError("Low battery")
            return status
        with record_calibration(tracker, output, max_commands=200,
                                on_pose=handoff.observe if handoff is not None else None) as recorder:
            def read_pose(airborne):
                check_operator(drone)
                recorder.check_continuity()
                p = _read_pose(tracker.latest_status, monotonic(), nose_axis=NOSE_AXIS)
                return guard.accept(p, airborne)

            def wait_telemetry(airborne, timeout):
                deadline = monotonic() + timeout
                while True:
                    p = read_pose(airborne)
                    if telemetry().fresh:
                        return p
                    if monotonic() >= deadline:
                        raise RuntimeError("SDK telemetry not fresh")
                    sleep(0.025)

            def before_takeoff():
                nonlocal authorized
                p = wait_telemetry(False, 0.5)
                if math.dist(p.position, ground.position) > 0.02 or abs(_angle_delta(p.yaw, ground.yaw)) > 3:
                    raise RuntimeError("Ground pose changed; repeat preflight")
                summary["takeoff_authorized_at"] = monotonic()
                authorized = True

            try:
                recorder.wait_until_ready()
                with recover_sdk_landing(drone):
                    try:
                        with drone.flight(before_takeoff=before_takeoff):
                            summary["takeoff_returned_at"] = monotonic()
                            anchor = wait_telemetry(True, 0.5)
                            summary["airborne_anchor_received_at"] = anchor.received
                            summary["airborne_height_m"] = anchor.position[1] - ground.position[1]
                            summary["airborne_offset_m"] = math.hypot(anchor.position[0] - ground.position[0],
                                                                      anchor.position[2] - ground.position[2])
                            if handoff is not None:
                                shadow_at = monotonic()
                                summary["handoff_shadow"]["evaluated_at"] = shadow_at
                                try:
                                    state, _ = handoff.prepare_observed(
                                        shadow_at, lambda snapshot, now: _read_pose(snapshot, now, nose_axis=NOSE_AXIS))
                                    summary["handoff_shadow"].update(asdict(state), status="available")
                                except (RuntimeError, ValueError) as error:
                                    summary["handoff_shadow"].update(status="unavailable", error=str(error))
                            run_hold_control(drone, recorder, read_pose, telemetry, monotonic,
                                             anchor, settings, baseline_only, summary)
                    finally:
                        if authorized and not drone.sdk_landing_pending:
                            confirm_physical_landing(drone)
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
                write_optitrack_metadata(output / "trial.json", summary)
                print(f"Recording: {output}")


if __name__ == "__main__":
    main()

"""Short, supervised native-hover versus experimental horizontal PD test.

No translation reference, yaw or altitude commands. Run on Windows only for
hardware; without --fly this module never connects. LR gain is not calibrated.
"""
from __future__ import annotations

import argparse
import math
from dataclasses import dataclass

NOSE_AXIS = "-Z"
RC_LIMIT = 4
KP = 20.0  # RC / m; preliminary, deliberately below the old inverse model
KD = 8.0   # RC / (m/s)
BASELINE_S = 2.0
HOLD_S = 4.0
HARD_RADIUS = 0.50
Y_BOUNDS = (0.35, 1.50)


@dataclass(frozen=True)
class HoldSettings:
    kp: float = KP
    kd: float = KD
    rc_limit: int = RC_LIMIT
    baseline_s: float = BASELINE_S

    def __post_init__(self):
        if not (math.isfinite(self.kp) and 0 <= self.kp <= KP):
            raise ValueError(f"kp must be between 0 and {KP}")
        if not (math.isfinite(self.kd) and 0 <= self.kd <= KD):
            raise ValueError(f"kd must be between 0 and {KD}")
        if type(self.rc_limit) is not int or not 1 <= self.rc_limit <= RC_LIMIT:
            raise ValueError(f"rc-limit must be an integer between 1 and {RC_LIMIT}")
        if not (math.isfinite(self.baseline_s) and 0 <= self.baseline_s <= BASELINE_S):
            raise ValueError(f"baseline-s must be between 0 and {BASELINE_S}")

    def duration(self, baseline_only):
        if baseline_only:
            if self.baseline_s == 0:
                raise ValueError("baseline-only needs a positive baseline duration")
            return self.baseline_s
        return self.baseline_s + HOLD_S

    def active(self, elapsed, baseline_only):
        return not baseline_only and elapsed >= self.baseline_s


def horizontal_rc(error, velocity, yaw_deg, settings=HoldSettings()):
    """World XZ error/velocity -> (LR, FB), +X forward/+Z right at yaw 0."""
    if not all(map(math.isfinite, (*error, *velocity, yaw_deg))):
        raise ValueError("Nonfinite controller input")
    wx, wz = (settings.kp * e - settings.kd * v for e, v in zip(error, velocity))
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    fb, lr = c * wx - s * wz, s * wx + c * wz
    scale = max(1.0, abs(lr) / settings.rc_limit, abs(fb) / settings.rc_limit)
    return round(lr / scale), round(fb / scale)


@dataclass
class Velocity:
    last: tuple[float, float] | None = None
    stamp: float | None = None
    value: tuple[float, float] = (0.0, 0.0)

    def update(self, xz, stamp):
        if self.stamp is not None:
            dt = stamp - self.stamp
            if dt < 0:
                raise ValueError("Pose clock regressed")
            if dt == 0:
                return self.value
            self.value = tuple(v + (p - q - dt * v) / (0.2 + dt)
                               for p, q, v in zip(xz, self.last, self.value))
        self.last, self.stamp = xz, stamp
        return self.value


def check_volume(position, ground):
    if math.hypot(position[0] - ground[0], position[2] - ground[2]) >= HARD_RADIUS:
        raise RuntimeError("Horizontal laboratory boundary reached")
    if not Y_BOUNDS[0] < position[1] - ground[1] < Y_BOUNDS[1]:
        raise RuntimeError("Laboratory height boundary reached")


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
    args = parser.parse_args(argv)
    try:
        settings = HoldSettings(args.kp, args.kd, args.rc_limit, args.baseline_s)
        settings.duration(args.baseline_only)
    except ValueError as exc:
        parser.error(str(exc))
    return args, settings


def main():
    args, settings = parse_args()
    print(f"Baseline {settings.baseline_s}s; horizontal PD {0 if args.baseline_only else HOLD_S}s; "
          f"Kp={settings.kp}, Kd={settings.kd}, RC cap {settings.rc_limit}.")
    if not args.fly:
        print("Plan only; no hardware connection.")
        return
    live(args.baseline_only, settings)


def live(baseline_only, settings=HoldSettings()):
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
    from drone_capture.models import RC
    from drone_capture.storage.calibration import record_calibration
    from drone_capture.storage.optitrack import write_optitrack_metadata
    from drone_capture.trajectory import _angle_delta
    from drone_capture.ui.sdk_recovery import recover_sdk_landing
    from examples.drone.optitrack_calibration import confirm_physical_landing
    from scripts.physical_orbit import check_operator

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
        def telemetry():
            status = drone.telemetry_status()
            if status.battery_percent is not None and status.battery_percent < dc["min_battery"]:
                raise RuntimeError("Low battery")
            return status
        with record_calibration(tracker, output, max_commands=200) as recorder:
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
                authorized = True

            try:
                recorder.wait_until_ready()
                with recover_sdk_landing(drone):
                    try:
                        with drone.flight(before_takeoff=before_takeoff):
                            anchor = wait_telemetry(True, 0.5)
                            summary["reference_xyz_m"] = anchor.position
                            summary["reference_yaw_deg"] = anchor.yaw
                            start = monotonic()
                            velocity = Velocity()
                            duration = settings.duration(baseline_only)

                            def sample():
                                p = read_pose(True)
                                if not telemetry().fresh:
                                    raise RuntimeError("SDK telemetry stale")
                                if abs(_angle_delta(p.yaw, anchor.yaw)) > 15:
                                    raise RuntimeError("Yaw drift exceeded laboratory bound")
                                if abs(p.position[1] - anchor.position[1]) > 0.20:
                                    raise RuntimeError("Altitude drift exceeded laboratory bound")
                                elapsed = monotonic() - start
                                xz = p.position[0], p.position[2]
                                error = anchor.position[0] - xz[0], anchor.position[2] - xz[1]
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

"""Plan offline, check on the ground or fly one supervised SDK orbit."""

import argparse
import csv
import json
import logging
import math
import shutil
import sys
from datetime import datetime
from dataclasses import asdict
from pathlib import Path
from time import monotonic, sleep

from drone_capture._optitrack_hold import _DEFAULT_HORIZONTAL_RESPONSE, _continuous, _PoseHold, _read_pose
from drone_capture.capture.video_sync import VideoFrameSampler
from drone_capture.config import _required_section, load_drone_config, load_optitrack_config, load_wifi_config
from drone_capture.hardware.optitrack import OptiTrackDriver
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.trajectory import CaptureWaypoint, TimedTrajectory, _angle_delta
from drone_capture.ui.sdk_recovery import handle_sdk_landing
from examples.drone._optitrack_mapping import load_mapping
from scripts.orbit_recording import OrbitRecording
from scripts.orbit_launch import OrbitStartup, OrbitTakeoffHistory, HOLD_S, BLEND_S
from scripts.horizontal_hold_math import check_volume as check_lab_volume

ROOT = Path(__file__).resolve().parents[1]
RC_LIMIT = 10
SEGMENTS = 120
TAKEOFF_TIMEOUT_S = 8.0


def settings(config):
    options = _required_section(config, "physical_orbit")
    if options.get("nose_axis", "+X") not in ("+X", "-Z"):
        raise ValueError("Expected physical_orbit.nose_axis +X or -Z.")
    if options.get("height_reference", "absolute") not in ("launch", "absolute"):
        raise ValueError("Expected height_reference launch or absolute.")
    for key in ("center_xz_m", "x_bounds_m", "y_bounds_m", "z_bounds_m"):
        pair = options.get(key)
        if (
            not isinstance(pair, list)
            or len(pair) != 2
            or not all(type(v) in (int, float) and math.isfinite(v) for v in pair)
            or ("bounds" in key and pair[0] >= pair[1])
        ):
            raise ValueError(f"Invalid physical_orbit.{key}")
    for key in (
        "radius_m",
        "height_y_m",
        "object_radius_m",
        "clearance_m",
        "speed_m_s",
        "yaw_rate_deg_s",
        "max_flight_seconds",
        "battery_percent_per_minute",
    ):
        v = options.get(key)
        if type(v) not in (int, float) or not math.isfinite(v) or (v <= 0 and key != "height_y_m"):
            raise ValueError(f"Invalid physical_orbit.{key}")
    cx, cz = options["center_xz_m"]
    radius, height = options["radius_m"], options["height_y_m"]
    if options.get("height_reference") == "launch" and options["y_bounds_m"][0] <= 0:
        raise ValueError("Relative flight heights must be above the launch pad.")
    if radius * math.cos(math.pi / SEGMENTS) <= options["object_radius_m"] + options["clearance_m"]:
        raise ValueError("Orbit cuts into object clearance.")
    for sign in (-1, 1):
        check_volume(options, (cx + sign * radius, height, cz + sign * radius), phase="planned orbit")
    if options["yaw_rate_deg_s"] > 0.380 * RC_LIMIT:
        raise ValueError("Yaw rate exceeds the controller model at the RC limit.")
    return options


def check_volume(o, position, *, ground=False, phase="flight"):
    x, y, z = position
    cx, cz = o["center_xz_m"]
    distance = math.hypot(x - cx, z - cz)
    if distance <= o["object_radius_m"] + o["clearance_m"]:
        if ground:
            raise RuntimeError(
                f"object_clearance (launch): {distance:.3f} m from object center. "
                f"Place the drone on the {o['radius_m']:g} m ring facing the center."
            )
        raise RuntimeError("object_clearance")
    violations = []
    for axis, value in zip("xyz", position):
        low, high = o[f"{axis}_bounds_m"]
        if ground and axis == "y":
            if y >= o["height_y_m"]:
                raise RuntimeError(
                    f"Launch Y {y:.3f} m must be below orbit Y {o['height_y_m']:.3f} m. "
                    "Check height_reference and the Motive origin."
                )
        elif not low < value < high:
            violations.append(
                f"{axis.upper()}={value:.4f} m, require {low:g} < {axis.upper()} < {high:g} ({axis}_bounds_m)"
            )
    if violations:
        raise RuntimeError(f"outside_flight_volume ({phase}): " + ", ".join(violations))


def routes(o, start, yaw):
    """Approach radially from the observed hover, never across the object."""
    check_volume(o, start)
    cx, cz = o["center_xz_m"]
    angle = math.atan2(start[2] - cz, start[0] - cx)
    points = []
    for i in range(SEGMENTS + 1):
        a = angle + math.tau * (i % SEGMENTS) / SEGMENTS
        x, z = math.cos(a), math.sin(a)
        points.append(CaptureWaypoint(cx + o["radius_m"] * x, o["height_y_m"], cz + o["radius_m"] * z, -x, -z, False))
    limits = {"speed_m_s": o["speed_m_s"], "yaw_rate_deg_s": o["yaw_rate_deg_s"], "ramp_seconds": 1.0}
    orbit = TimedTrajectory(points, **limits)
    approach = None
    if math.dist(start, orbit.at(0).position) > 1e-6 or abs(_angle_delta(points[0].yaw_deg, yaw)) > 1e-6:
        heading = math.radians(yaw)
        initial = CaptureWaypoint(*start, math.cos(heading), -math.sin(heading), False)
        approach = TimedTrajectory([initial, points[0]], **limits)
    return approach, orbit


def plan(config, *, physical=False, launch_recovery=False):
    o = settings(config)
    drone = load_drone_config(config)
    tracker = load_optitrack_config(config)
    load_wifi_config(config)
    cx, cz = o["center_xz_m"]
    _, orbit = routes(o, (cx + o["radius_m"], o["height_y_m"], cz), 180)
    seconds = o["max_flight_seconds"]
    required = drone["min_battery"] + math.ceil(10 * o["battery_percent_per_minute"] / 60)
    if seconds <= 10 or required > 100:
        raise ValueError("Insufficient time or battery budget for takeoff.")
    result = {
        "settings": o,
        "body": tracker["rigid_body_id"],
        "min_battery": drone["min_battery"],
        "required_battery": required,
        "orbit_seconds": orbit.duration,
        "rc_limit": RC_LIMIT,
        "pose_basis": f"rigid body, Y up, {o.get('nose_axis', '+X')} nose",
        "camera_calibrated": False,
        "launch_recovery": launch_recovery,
    }
    try:
        if (config.parent / "data/optitrack_calibration/mapping.json").is_file():
            response = load_mapping(config)
            if o.get("nose_axis") == "-Z":
                # Local calibration files store vectors in the raw marker frame.
                response = tuple((-z, x) for x, z in response)
            result["response_source"] = "local_mapping"
        else:
            response = _DEFAULT_HORIZONTAL_RESPONSE
            result["response_source"] = "Jan baseline, unverified on this drone"
        if launch_recovery and result["response_source"] != "local_mapping":
            raise ValueError("Launch recovery requires a local horizontal mapping.")
        (lx, lz), (fx, fz) = response
        if fx <= 0 or lz <= 0 or lx * fz >= fx * lz:
            raise ValueError("Measured FB/LR directions disagree with the configured nose axis.")
        # Inward-facing circular motion is along body -Z. Solve the same LR/FB system as _PoseHold.
        lateral = RC_LIMIT * abs(lx * fz - fx * lz) / max(abs(lx), abs(fx))
        if o["speed_m_s"] > lateral:
            raise ValueError("Orbit speed exceeds the measured lateral RC response.")
        result.update(horizontal_response=response, lateral_limit_m_s=lateral)
    except (ValueError, KeyError, TypeError, OSError) as exc:
        if physical:
            raise
        result["flight_blocked"] = str(exc)
    return result


def _operator_key():
    import msvcrt

    while msvcrt.kbhit():
        key = msvcrt.getwch()
        if key in ("\x00", "\xe0"):
            msvcrt.getwch()
        elif key.lower() == "e":
            return "emergency"
        elif key in (" ", "\x1b"):
            return "abort"


def check_operator(drone):
    key = _operator_key()
    if key == "emergency":
        drone.emergency_stop()
        raise RuntimeError("manual_emergency")
    if key == "abort":
        raise RuntimeError("operator_abort")


def _pose(tracker, result, previous=None):
    body = result["body"]
    pose = _read_pose(tracker.latest_status, monotonic(), nose_axis=result.get("settings", {}).get("nose_axis", "+X"))
    if (
        pose is None
        or pose.body != body
        or previous
        and (
            pose.stream != previous.stream
            or pose.frame <= previous.frame
            or pose.received <= previous.received
            or not _continuous(previous, pose)
        )
    ):
        raise RuntimeError("No new continuous OptiTrack pose for the configured body.")
    return pose


def _battery(status, minimum):
    if not status.fresh:
        raise RuntimeError("stale_sdk_telemetry")
    if status.battery_percent < minimum:
        raise RuntimeError("low_battery")


def _launch_geometry(o, pose, result):
    if o.get("height_reference") == "launch":
        # Resolve once before operator approval. Never move the envelope during flight.
        origin = result.setdefault("launch_origin_y_m", pose.position[1])
        o = o | {
            "height_y_m": origin + o["height_y_m"],
            "y_bounds_m": [origin + bound for bound in o["y_bounds_m"]],
            "height_reference": "absolute",
        }
    result["flight_settings"] = o
    result["launch_xyz_m"] = pose.position
    result["launch_yaw_deg"] = pose.yaw
    check_volume(o, pose.position, ground=True, phase="launch")
    x, _, z = pose.position
    cx, cz = o["center_xz_m"]
    bearing = math.degrees(math.atan2(z - cz, cx - x))
    result["center_bearing_deg"] = bearing
    result["heading_error_deg"] = _angle_delta(bearing, pose.yaw)


def _launch(o, pose, result):
    _launch_geometry(o, pose, result)
    available = result["battery_before"] - result["min_battery"]
    result["flight_budget_s"] = min(o["max_flight_seconds"], 60 * available / o["battery_percent_per_minute"])
    x, _, z = pose.position
    cx, cz = o["center_xz_m"]
    distance = abs(math.hypot(x - cx, z - cz) - o["radius_m"])
    startup = HOLD_S + BLEND_S if result.get("launch_recovery") else 0.
    if 10 + startup + distance / o["speed_m_s"] >= result["flight_budget_s"]:
        raise ValueError("Too little time to reach the circle. Start closer to the ring or recharge.")


def _ground(drone, tracker, sampler, record, result):
    deadline = monotonic() + 10
    while monotonic() < deadline:
        status = drone.telemetry_status()
        if (
            status.fresh
            and record.pose_count
            and record.last_saved is not None
            and monotonic() - record.last_saved < 0.5
            and sampler.latest() is not None
        ):
            break
        if record.errors:
            raise RuntimeError(str(record.errors))
        sleep(0.05)
    else:
        raise TimeoutError("Video, telemetry or raw pose recording not ready.")
    _battery(status, result["required_battery"])
    first = _pose(tracker, result)
    sleep(0.1)
    pose = _pose(tracker, result, first)
    result["battery_before"] = status.battery_percent
    if result["mode"] == "flight":
        _launch(result["settings"], pose, result)
    else:
        result.update(ground_xyz_m=pose.position, ground_yaw_deg=pose.yaw)
        # Report geometry independently of the camera and tracking checks.
        if "settings" in result:
            try:
                _launch_geometry(result["settings"], pose, result)
            except RuntimeError as error:
                result["geometry_warning"] = str(error)
    record.event("ready", status.battery_percent)
    return pose


def _control(drone, tracker, record, result, ground, *, takeoff_history=None):
    o = result["flight_settings"]
    nose_axis = o.get("nose_axis", "+X")
    start = result["takeoff_requested_at"]
    deadline = start + result["flight_budget_s"]
    startup = None
    if takeoff_history is not None:
        check_operator(drone)
        _battery(drone.telemetry_status(), result["min_battery"])
        snapshot = tracker.latest_status
        now = monotonic()
        if now >= min(deadline, start + TAKEOFF_TIMEOUT_S):
            raise TimeoutError("Takeoff supervision deadline reached")
        state, controller = takeoff_history.prepare(
            snapshot, now, horizontal_response=result["horizontal_response"], rc_limit=RC_LIMIT)
        approach, orbit = routes(o, state.reference.position, state.reference.yaw_deg)
        startup = OrbitStartup(state, ground, approach, orbit, center=o["center_xz_m"],
                               clearance=o["object_radius_m"] + o["clearance_m"])
        entry = startup.entry
        total = startup.duration
        result.update(launch_handoff=asdict(state), stabilization_seconds=HOLD_S,
                      blend_seconds=BLEND_S, hover_xyz_m=state.airborne_xyz_m)
        if monotonic() + HOLD_S + BLEND_S + entry >= deadline:
            raise TimeoutError("Insufficient time for stabilization and approach.")
    else:
        # A blocking SDK takeoff can make the first cached telemetry age indeterminate.
        ready_by = min(deadline, monotonic() + 0.35)
        previous = None
        while monotonic() < ready_by:
            check_operator(drone)
            status = drone.telemetry_status()
            snapshot = tracker.latest_status
            pose = _read_pose(snapshot, monotonic(), nose_axis=nose_axis)
            if (
                not pose
                or pose.body != ground.body
                or pose.stream != ground.stream
                or pose.frame <= ground.frame
                or pose.received <= ground.received
            ):
                raise RuntimeError("invalid_hover_pose")
            if pose.position[1] <= ground.position[1]:
                raise RuntimeError("No measured rise after takeoff.")
            check_volume(o, pose.position, phase="after takeoff")
            if previous is not None:
                if not _continuous(previous, pose):
                    raise RuntimeError("discontinuous_hover")
                if status.fresh and pose.frame > previous.frame and pose.received > previous.received:
                    _battery(status, result["min_battery"])
                    break
            previous = pose
            sleep(0.05)
        else:
            raise TimeoutError("No fresh flight state after takeoff.")
        approach, orbit = routes(o, pose.position, pose.yaw)
        entry = approach.duration if approach else 0.0
        total = entry + orbit.duration
        result["hover_xyz_m"] = pose.position
        if monotonic() + entry >= deadline:
            raise TimeoutError("Insufficient time to reach the circle.")
        controller = _PoseHold(snapshot, rc_limit=RC_LIMIT, horizontal_response=result["horizontal_response"],
                               nose_axis=nose_axis)
    result["approach_seconds"] = entry
    phase = 0.0
    last = monotonic()
    record.event("hover_valid")
    if startup is not None:
        record.event("launch_stabilization_started")

    def sample():
        nonlocal phase, last
        check_operator(drone)
        status = drone.telemetry_status()
        snapshot = tracker.latest_status
        now = monotonic()
        current = _read_pose(snapshot, now, nose_axis=nose_axis)
        if now + 0.1 >= deadline:
            result["termination"] = "flight_budget_reached"
            return None
        try:
            _battery(status, result["min_battery"])
        except RuntimeError:
            record.event("telemetry_stop", status)
            raise
        if current:
            if current.body != ground.body or current.stream != ground.stream:
                raise RuntimeError("tracking_identity_changed")
            check_volume(o, current.position)
        holding = controller.recovering
        dt, last = now - last, now
        target = min(total, phase + (dt if current and not holding else 0))
        ref = (startup.reference_at(target) if startup is not None else
               approach.at(target) if target < entry else orbit.at(target - entry))
        command = controller.step(snapshot, now=now, reference=ref)
        if controller.recovering != holding:
            record.event("tracking_hold" if controller.recovering else "tracking_recovered")
        if startup is not None and phase < HOLD_S + BLEND_S:
            if current is None or controller.recovering:
                raise RuntimeError("Tracking lost during launch stabilization")
            command = startup.command(command, current, controller.velocity_xyz_m_s, target)
            if phase < HOLD_S <= target:
                record.event("launch_stabilization_finished")
        if not controller.recovering:
            phase = target
        measured = (*current.position, current.yaw) if current else (None,) * 4
        errors = (
            (math.dist(current.position, ref.position), abs(_angle_delta(ref.yaw_deg, current.yaw)))
            if current
            else (None, None)
        )
        record.log(
            "flight",
            now,
            now - start,
            startup.phase_name(phase) if startup is not None else "approach" if phase < entry else "orbit",
            phase,
            bool(current),
            snapshot.age_seconds,
            *measured,
            *ref.position,
            ref.yaw_deg,
            *errors,
            status.battery_percent,
            status.fresh,
            status.age_upper_bound_seconds,
            snapshot.state,
            "hold" if controller.recovering else "run",
        )
        if phase >= total:
            result["reference_completed"] = True
            return None
        return command

    drone.rc_feedback(sample, on_dispatch_timed=record.dispatched, flight_deadline=deadline)


def _save(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")
    temp.replace(path)


def _session(drone, tracker, record, result, fly):
    queried = drone.status()["battery_percent"]
    if queried < result["required_battery"]:
        raise RuntimeError("Insufficient battery for planned flight and reserve.")
    if not fly:
        with drone.camera() as reader, VideoFrameSampler(reader, on_frame=record.observe) as sampler:
            _ground(drone, tracker, sampler, record, result)
        result["termination"] = "ground_check"
        return

    def prepare(sampler):
        nonlocal ground, video
        video = sampler
        ground = _ground(drone, tracker, sampler, record, result)
        _save(record.output / "preflight.json", result)
        print(json.dumps(result, indent=2))
        flight = result["flight_settings"]
        low, high = flight["y_bounds_m"]
        print(f"Motive Y (m): launch {ground.position[1]:.3f}, orbit {flight['height_y_m']:.3f}, "
              f"allowed {low:.3f} to {high:.3f}")
        if result.get("launch_recovery"):
            print("Experimental launch recovery: confirm measured LR/FB both signs, UD/yaw and braking; "
                  "inspect the aircraft after the incident and verify protected floor and landing reserve.")
        answer = input(
            f"Confirm Y up, body {flight.get('nose_axis', '+X')} nose, heading to center "
            f"(error {result['heading_error_deg']:.1f} deg), protected volume, observer, independent recovery, "
            "ground and stopped motors. "
            "Space/Esc = LAND, E = immediate motor cutoff (fall!). Type VZLET to take off: "
        )
        if answer.strip() != "VZLET":
            raise RuntimeError("authorization_declined")
        drone.telemetry_status()

    def authorize():
        nonlocal ground, takeoff_history
        status = drone.telemetry_status()
        _battery(status, result["required_battery"])
        result["battery_before"] = status.battery_percent
        approved = ground
        ground = _pose(tracker, result, ground)
        if result.get("launch_recovery") and (math.dist(ground.position, approved.position) > .02
                or abs(_angle_delta(ground.yaw, approved.yaw)) > 3):
            raise RuntimeError("Ground pose changed; repeat preflight")
        _launch(result["settings"], ground, result)
        if video.latest() is None or monotonic() - record.last_saved > 0.5 or record.errors or record.log_drops:
            raise RuntimeError("Recording not ready at takeoff.")
        result["takeoff_requested_at"] = monotonic()
        record.event("takeoff_requested")
        if result.get("launch_recovery"):
            o = result["flight_settings"]
            ascent_options = o | {"y_bounds_m": [ground.position[1] - .02, o["y_bounds_m"][1]]}

            def validate_ascent(position):
                check_volume(ascent_options, position, phase="takeoff")
                check_lab_volume(position, ground.position, ascending=True)

            takeoff_history = OrbitTakeoffHistory(
                ground, started_at=result["takeoff_requested_at"], nose_axis=o.get("nose_axis", "+X"),
                validate_ascent=validate_ascent,
                validate_airborne=lambda p: check_volume(o, p, phase="after takeoff"))

    def during_takeoff():
        check_operator(drone)
        _battery(drone.telemetry_status(), result["min_battery"])
        snapshot = tracker.latest_status
        now = monotonic()
        if now >= result["takeoff_requested_at"] + min(TAKEOFF_TIMEOUT_S, result["flight_budget_s"]):
            raise TimeoutError("Takeoff supervision deadline reached")
        pose = takeoff_history.observe(snapshot, now)
        if abs(_angle_delta(pose.yaw, ground.yaw)) > 20:
            raise RuntimeError("Unexpected yaw change during takeoff")

    ground = video = takeoff_history = None
    # DJITelloPy normally prints each RC packet synchronously.
    logger = logging.getLogger("djitellopy")
    level = logger.level
    logger.setLevel(logging.WARNING)
    try:
        options = {"during_takeoff": during_takeoff} if result.get("launch_recovery") else {}
        with drone.video_flight(
            prepare_video=prepare, before_takeoff=authorize, on_frame=record.observe,
            require_landing_confirmation=True, **options
        ):
            result["control_start"] = monotonic()
            try:
                _control(drone, tracker, record, result, ground, takeoff_history=takeoff_history)
                result.setdefault("termination", "reference_completed")
            except BaseException as exc:
                result["termination"] = "operator_interrupt" if isinstance(exc, KeyboardInterrupt) else str(exc)
                raise
            finally:
                result["control_end"] = monotonic()
                record.event("control_end", result.get("termination"))
    finally:
        if drone.sdk_landing_pending:
            primary = sys.exception()
            try:
                record.event("awaiting_physical_confirmation")
            finally:
                handle_sdk_landing(drone, on_command=lambda command: record.event("operator", command))
            if primary is not None:
                primary.preserve_drone_wifi = False
            result["landing_confirmed"] = True
            record.event("physically_confirmed")
            try:
                video.latest()
            except RuntimeError as error:
                record.errors["sampler"] = str(error)
        logger.setLevel(level)


def acquire(output, *, config, fly, launch_recovery=False):
    drone_options = load_drone_config(config)
    result = plan(config, physical=True, launch_recovery=launch_recovery) if fly else {
        "body": load_optitrack_config(config)["rigid_body_id"],
        "required_battery": drone_options["min_battery"],
    }
    if not fly:
        try:
            result["settings"] = settings(config)
        except (ValueError, RuntimeError) as error:
            result["geometry_warning"] = str(error)
    output = Path(output).resolve()
    if any(output.is_relative_to(ROOT / name) for name in ("_old", "data", ".venv", ".uv-cache", ".git")):
        raise ValueError("Choose a new directory outside protected folders.")
    if fly and (sys.platform != "win32" or not sys.stdin.isatty()):
        raise RuntimeError("Flight requires an interactive Windows console.")
    output.mkdir(parents=True, exist_ok=False)
    # Reserve an estimate of 30 JPEGs/s at 300 KiB each plus log space.
    duration = result["settings"]["max_flight_seconds"] if fly else 10
    if shutil.disk_usage(output).free < (100 * 2**20 + duration * 30 * 300 * 1024):
        raise OSError("Insufficient free space for recording.")
    result.update(
        synthetic=False, mode="flight" if fly else "ground", landing_confirmed=False, reference_completed=False
    )
    _save(output / "plan.json", result)
    record = None
    drone_options["min_battery"] = result["required_battery"]
    try:
        with (
            drone_wifi(config),
            OptiTrackDriver(**load_optitrack_config(config)) as tracker,
            TelloDriver(**drone_options, rc_limit=RC_LIMIT) as drone,
        ):
            record = OrbitRecording(output, tracker)
            with record:
                _session(drone, tracker, record, result, fly)
    except (Exception, KeyboardInterrupt) as exc:  # noqa: BLE001 - preserve partial data for any SDK failure
        result.setdefault("termination", "interrupted" if isinstance(exc, KeyboardInterrupt) else str(exc))
        result.update(error=repr(exc), cleanup_errors=getattr(exc, "__notes__", []))
    if record:
        result.update(record.summary())
    _save(output / "result.json", result)
    if result["landing_confirmed"]:
        from scripts.analyze_physical_orbit import analyze

        try:
            result.update(analyze(output, output / "analysis"))
        except (OSError, ValueError, RuntimeError, ImportError, csv.Error) as exc:
            result["analysis_error"] = repr(exc)
        _save(output / "result.json", result)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("mode", choices=("plan", "preflight", "fly"), nargs="?", default="plan")
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--config", type=Path, default=ROOT / "config.yaml")
    parser.add_argument("--physical", action="store_true", help="Allow real hardware access.")
    parser.add_argument("--launch-recovery", action="store_true",
                        help="Experimental supervised startup; requires local calibration and validation.")
    args = parser.parse_args(argv)
    if args.mode == "plan":
        print(json.dumps(plan(args.config, launch_recovery=args.launch_recovery), indent=2))
        return
    if args.launch_recovery and args.mode != "fly":
        parser.error("Launch recovery is supported for plan or experimental flight only.")
    if not args.physical:
        parser.error("Hardware access requires --physical.")
    output = args.output or ROOT / "tmp" / f"orbit-{args.mode}-{datetime.now():%Y%m%d-%H%M%S-%f}"
    print(f"Session: {output}")
    result = acquire(output, config=args.config, fly=args.mode == "fly", launch_recovery=args.launch_recovery)
    print(json.dumps(result, indent=2))
    if warning := result.get("geometry_warning") or result.get("error"):
        print(warning)
    if "error" in result or "analysis_error" in result:
        raise SystemExit(1)


if __name__ == "__main__":
    main()

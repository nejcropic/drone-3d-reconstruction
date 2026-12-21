"""Plan offline, check or record on the ground, or fly one supervised SDK orbit."""

import argparse
import csv
import json
import logging
import math
import shutil
import sys
from datetime import datetime
from dataclasses import asdict
from itertools import pairwise
from pathlib import Path
from time import monotonic, sleep

from drone_capture.flight.optitrack_hold import _continuous, _read_pose
from drone_capture.capture.video_sync import VideoFrameSampler
from drone_capture.config import _required_section, load_drone_config, load_optitrack_config, load_wifi_config
from drone_capture.hardware.optitrack import OptiTrackDriver
from drone_capture.hardware.tello import TelloDriver
from drone_capture.hardware.wifi import drone_wifi
from drone_capture.trajectory import CaptureWaypoint, MotionReference, TimedTrajectory, _angle_delta
from drone_capture.ui.sdk_recovery import handle_sdk_landing
from examples.drone._optitrack_mapping import load_mapping
from drone_capture.flight.orbit_recording import OrbitRecording
from drone_capture.flight.orbit_launch import STABILIZE_MIN_S, OrbitStartup, OrbitTakeoffHistory
from drone_capture.flight.orbit_path import SEGMENT_DEG, AdaptiveSpeed, ring_waypoints, visible_band_m
from drone_capture.flight.horizontal_hold_math import FIT_GAIN
from drone_capture.flight.horizontal_hold_math import LAND_DRIFT_ACCEL_M_S2, land_travel_s

ROOT = Path(__file__).resolve().parents[2]
# physical_orbit.controller (kp, kd, rc_limit) is chosen in config.yaml; the rationale for the
# current 1.5 / 1.0 / 20 is in docs/lab/2026-12-17_flight20.md.
# Only identified response of this aircraft: FB+10, 1.29 cm/s per RC (LAB_2026-12-15.md, section 4).
# LR is assumed equal in the body frame; this is unverified (DYNAMICS_2026-12-17.md, section 2).
MEASURED_RESPONSE = ((0.0, FIT_GAIN), (FIT_GAIN, 0.0))
# Cancels a persistent drift without overshoot in the modelled plant (docs/PRVI_OBLET.md).
INTEGRAL_GAIN = 0.1
TAKEOFF_TIMEOUT_S = 8.0
# --accept-takeoff-drift: wait for the late takeoff ACK until the Tello's own 15 s
# no-command auto-land, and LAND only on the actual volume, not on predicted travel.
DRIFT_TAKEOFF_TIMEOUT_S = 15.0
# Tracking monitor during approach and orbit. The reference waits while the
# aircraft lags; a larger error or a long wait means insufficient authority.
TRACKING_PAUSE_M = 0.12
TRACKING_ABORT_M = 0.30
TRACKING_STALL_S = 20.0
# Bounded RC slot lateness; one late packet only prolongs the previous command.
RC_MAX_LATENESS_S = 0.2
# baseline: constant reference speed; improved: slows down while tracking or sharpness is poor.
STRATEGIES = ("baseline", "improved")
# The adaptive reference must finish this long before the flight deadline.
ADAPTIVE_RESERVE_S = 5.0


def settings(config, heights=None):
    options = _required_section(config, "physical_orbit")
    if heights:
        options = options | {"heights_y_m": sorted(heights)}
    if options.get("nose_axis", "+X") not in ("+X", "-Z"):
        raise ValueError("Expected physical_orbit.nose_axis +X or -Z.")
    if options.get("height_reference", "absolute") not in ("launch", "absolute"):
        raise ValueError("Expected height_reference launch or absolute.")
    if options.get("direction", 1) not in (1, -1):
        raise ValueError("Expected physical_orbit.direction 1 or -1.")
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
    heights = options.get("heights_y_m", [options["height_y_m"]])
    if (not isinstance(heights, list) or not heights
            or not all(type(h) in (int, float) and math.isfinite(h) for h in heights)
            or any(b <= a for a, b in pairwise(heights))):
        raise ValueError("Expected physical_orbit.heights_y_m as increasing heights.")
    options = options | {"heights_y_m": heights, "height_y_m": heights[0]}
    cx, cz = options["center_xz_m"]
    radius = options["radius_m"]
    if options.get("height_reference") == "launch" and options["y_bounds_m"][0] <= 0:
        raise ValueError("Relative flight heights must be above the launch pad.")
    if radius * math.cos(math.radians(SEGMENT_DEG / 2)) <= options["object_radius_m"] + options["clearance_m"]:
        raise ValueError("Orbit cuts into object clearance.")
    for sign in (-1, 1):
        for height in (heights[0], heights[-1]):
            check_volume(options, (cx + sign * radius, height, cz + sign * radius), phase="planned orbit")
    gains = options.get("controller")
    if (not isinstance(gains, dict) or gains.keys() != {"kp", "kd", "rc_limit"}
            or type(gains["rc_limit"]) is not int or not 1 <= gains["rc_limit"] <= 100
            or not all(type(gains[k]) in (int, float) and math.isfinite(gains[k]) for k in ("kp", "kd"))
            or gains["kp"] <= 0 or gains["kd"] < 0):
        raise ValueError("Expected physical_orbit.controller with kp > 0, kd >= 0 and integer rc_limit 1-100.")
    if options["yaw_rate_deg_s"] > 0.380 * gains["rc_limit"]:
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
    """Approach radially from the observed hover, never across the object, then the ring path."""
    check_volume(o, start)
    cx, cz = o["center_xz_m"]
    points = ring_waypoints(o, math.degrees(math.atan2(start[2] - cz, start[0] - cx)))
    limits = {"speed_m_s": o["speed_m_s"], "yaw_rate_deg_s": o["yaw_rate_deg_s"], "ramp_seconds": 1.0}
    orbit = TimedTrajectory(points, **limits)
    approach = None
    if math.dist(start, orbit.at(0).position) > 1e-6 or abs(_angle_delta(points[0].yaw_deg, yaw)) > 1e-6:
        heading = math.radians(yaw)
        initial = CaptureWaypoint(*start, math.cos(heading), -math.sin(heading), False)
        approach = TimedTrajectory([initial, points[0]], **limits)
    return approach, orbit


def _takeoff_timeout(result):
    return DRIFT_TAKEOFF_TIMEOUT_S if result.get("accept_takeoff_drift") else TAKEOFF_TIMEOUT_S


def check_touchdown(o, position, velocity, ground_y):
    """Raise if a LAND requested now could touch down outside the volume or inside the object clearance.

    LAND takes T = 0.7 s + h / 0.38 m/s (DYNAMICS_2026-12-17.md, section 5). The
    direction of travel during descent is not predictable: on the first orbit
    attempt it reversed and missed the constant-velocity point by 62 cm. In all
    three recorded descents the travel stayed below |v|·T + ½·a·T², so the
    whole disc of that radius must stay protected. Not a stopping distance.
    """
    t = land_travel_s(position[1] - ground_y)
    reach = math.hypot(velocity[0], velocity[2]) * t + 0.5 * LAND_DRIFT_ACCEL_M_S2 * t * t
    x, z = position[0], position[2]
    cx, cz = o["center_xz_m"]
    inside = all(low + reach < value < high - reach
                 for value, (low, high) in ((x, o["x_bounds_m"]), (z, o["z_bounds_m"])))
    if not inside or math.hypot(x - cx, z - cz) - reach <= o["object_radius_m"] + o["clearance_m"]:
        raise RuntimeError(f"projected_touchdown: LAND now could end up to {reach:.3f} m from X={x:.3f}, "
                           f"Z={z:.3f} m, outside the protected orbit volume")


def _arc_entry_deg(o):
    if not o.get("arcs"):
        return 0.0
    arc = min(o["arcs"], key=lambda a: a["height_y_m"])
    return (arc["start_deg"] + (arc["span_deg"] if o.get("direction", 1) < 0 else 0)) % 360


def _missing_arcs(path, heights):
    """Arcs that an earlier analysis reported as missing at the heights of this plan."""
    gaps = json.loads(Path(path).read_text(encoding="utf-8")).get("missing_views")
    if gaps is None:
        raise ValueError(f"{path} has no missing_views. Analyze the session with --strategy views.")
    arcs = [{k: float(g[k]) for k in ("height_y_m", "start_deg", "span_deg")} for g in gaps]
    if not arcs:
        raise ValueError("No views are missing.")
    for arc in arcs:
        if arc["height_y_m"] not in heights or not 0 <= arc["start_deg"] <= 360 or not 0 < arc["span_deg"] <= 360:
            raise ValueError(f"Missing view {arc} does not belong to the heights {heights} of this plan.")
    return arcs


def plan(config, *, physical=False, strategy="baseline", heights=None, recapture=None):
    """heights replaces the configured heights of this flight; recapture flies only the arcs in a summary.json."""
    o = settings(config, heights)
    if strategy not in STRATEGIES:
        raise ValueError(f"Expected strategy {' or '.join(STRATEGIES)}.")
    if recapture:
        o["arcs"] = _missing_arcs(recapture, o["heights_y_m"])
    drone = load_drone_config(config)
    tracker = load_optitrack_config(config)
    load_wifi_config(config)
    cx, cz = o["center_xz_m"]
    # Recapture time depends on the launch azimuth; plan it from the first missing arc.
    azimuth = math.radians(_arc_entry_deg(o))
    launch = cx + o["radius_m"] * math.cos(azimuth), o["height_y_m"], cz + o["radius_m"] * math.sin(azimuth)
    _, orbit = routes(o, launch, math.degrees(math.pi - azimuth))
    seconds = o["max_flight_seconds"]
    required = drone["min_battery"] + math.ceil(10 * o["battery_percent_per_minute"] / 60)
    if seconds <= 10 or required > 100:
        raise ValueError("Insufficient time or battery budget for takeoff.")
    result = {
        "settings": o,
        "body": tracker["rigid_body_id"],
        "min_battery": drone["min_battery"],
        "required_battery": required,
        "strategy": strategy,
        "orbit_seconds": orbit.duration,
        "launch_azimuth_deg": round(math.degrees(azimuth), 1) if recapture else None,
        # Heights on the object axis that the tilted camera sees at every flight height, same origin as height_y_m.
        "visible_object_y_m": [[round(v, 2) for v in visible_band_m(h, o["radius_m"])] for h in o["heights_y_m"]],
        "rc_limit": o["controller"]["rc_limit"],
        "pose_basis": f"rigid body, Y up, {o.get('nose_axis', '+X')} nose",
        "camera_calibrated": False,
        "integral_gain": INTEGRAL_GAIN,
    }
    try:
        if (config.parent / "data/optitrack_calibration/mapping.json").is_file():
            response = load_mapping(config)
            if o.get("nose_axis") == "-Z":
                # Local calibration files store vectors in the raw marker frame.
                response = tuple((-z, x) for x, z in response)
            result["response_source"] = "local_mapping"
        else:
            response = MEASURED_RESPONSE
            result["response_source"] = "FB+10 fit of this drone; LR assumed equal, unverified"
        (lx, lz), (fx, fz) = response
        if fx <= 0 or lz <= 0 or lx * fz >= fx * lz:
            raise ValueError("Measured FB/LR directions disagree with the configured nose axis.")
        # Inward-facing circular motion is along body -Z. Solve the same LR/FB system as _PoseHold.
        lateral = o["controller"]["rc_limit"] * abs(lx * fz - fx * lz) / max(abs(lx), abs(fx))
        if o["speed_m_s"] > lateral:
            raise ValueError("Orbit speed exceeds the measured lateral RC response.")
        result.update(horizontal_response=response, lateral_limit_m_s=lateral)
        if 10 + STABILIZE_MIN_S + orbit.duration >= seconds:
            raise ValueError(f"The path takes {orbit.duration:.0f} s, more than max_flight_seconds {seconds:g} allows "
                             "with takeoff. Fly each height separately with --heights.")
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
            "heights_y_m": [origin + h for h in o["heights_y_m"]],
            **({"arcs": [arc | {"height_y_m": origin + arc["height_y_m"]} for arc in o["arcs"]]} if "arcs" in o else {}),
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
    flight = result["flight_settings"]
    result["orbit_seconds"] = routes(flight, (x, flight["height_y_m"], z), pose.yaw)[1].duration
    if 10 + STABILIZE_MIN_S + distance / o["speed_m_s"] + result["orbit_seconds"] >= result["flight_budget_s"]:
        raise ValueError(f"Too little time for the approach and {result['orbit_seconds']:.0f} s on the ring. "
                         "Start closer to the ring or the first arc, or recharge.")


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


def _control(drone, tracker, record, result, ground, takeoff_history):
    """Measured-state handoff, settle, approach, planned ring path; return to land."""
    o = result["flight_settings"]
    # Full circles end on the measured sweep, separate arcs only with the reference.
    full_sweep = math.inf if o.get("arcs") else 360 * len(o.get("heights_y_m", [None]))
    speed = AdaptiveSpeed() if result.get("strategy") == "improved" else None
    speed_scale = 1.0
    nose_axis = o.get("nose_axis", "+X")
    center = o["center_xz_m"]
    start = result["takeoff_requested_at"]
    deadline = start + result["flight_budget_s"]
    check_operator(drone)
    _battery(drone.telemetry_status(), result["min_battery"])
    snapshot = tracker.latest_status
    now = monotonic()
    if now >= min(deadline, start + _takeoff_timeout(result)):
        raise TimeoutError("Takeoff supervision deadline reached")
    state, controller = takeoff_history.prepare(
        snapshot, now, horizontal_response=result["horizontal_response"], rc_limit=o["controller"]["rc_limit"],
        integral_gain=INTEGRAL_GAIN, kp=o["controller"]["kp"], kd=o["controller"]["kd"])
    approach, orbit = routes(o, state.reference.position, state.reference.yaw_deg)
    startup = OrbitStartup(state, approach, orbit, now=now,
                           check_landing=(lambda p, v: None) if result.get("accept_takeoff_drift") else
                           lambda p, v: check_touchdown(o, p, v, ground.position[1]))
    result.update(launch_handoff=asdict(state), hover_xyz_m=state.airborne_xyz_m, approach_seconds=startup.entry,
                  measured_sweep_deg=0.0)
    if now + STABILIZE_MIN_S + startup.duration >= deadline:
        raise TimeoutError("Insufficient time for stabilization, approach and the planned path.")
    phase = 0.0
    last = now
    paused_since = previous_angle = None
    record.event("hover_valid")
    record.event("launch_stabilization_started")

    def sample():
        nonlocal phase, last, paused_since, previous_angle, speed_scale
        check_operator(drone)
        status = drone.telemetry_status()
        record.sdk_state(status)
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
        target = phase
        ref = startup.reference_at(phase)
        error = math.dist(current.position, ref.position) if current else None
        action = "hold" if holding else "run"
        if not startup.stabilized:
            if current is None or holding:
                raise RuntimeError("Tracking lost during launch stabilization")
        elif current is not None and not holding:
            if error > TRACKING_ABORT_M:
                raise RuntimeError(f"tracking_error: {100 * error:.1f} cm from the reference")
            # Wait only for an aircraft that lags; one that is ahead must not stop the reference.
            ahead = sum((c - r) * v for c, r, v in zip(current.position, ref.position, ref.velocity)) > 0
            if speed:
                left = max(deadline - now - ADAPTIVE_RESERVE_S, 1e-3)
                speed_scale = speed.update(dt, error_m=error, yaw_error_deg=abs(_angle_delta(ref.yaw_deg, current.yaw)),
                                           relative_sharpness=record.relative_sharpness,
                                           required_scale=(startup.duration - phase) / left)
            if error <= TRACKING_PAUSE_M or ahead:
                target = min(startup.duration, phase + dt * speed_scale)
                paused_since = None
            else:
                action = "wait"
                paused_since = now if paused_since is None else paused_since
                if now - paused_since > TRACKING_STALL_S:
                    raise RuntimeError(f"tracking_stalled: reference waited {TRACKING_STALL_S:g} s")
            ref = startup.reference_at(target)
            if speed_scale != 1.0:
                ref = MotionReference(ref.position, ref.yaw_deg, tuple(v * speed_scale for v in ref.velocity),
                                      ref.yaw_rate_deg_s * speed_scale)
        command = controller.step(snapshot, now=now, reference=ref)
        if controller.recovering != holding:
            record.event("tracking_hold" if controller.recovering else "tracking_recovered")
        if not startup.stabilized and startup.stabilize(current.position, current.yaw,
                                                        controller.velocity_xyz_m_s, now):
            record.event("launch_stabilization_finished")
            if now + startup.duration >= deadline:
                raise TimeoutError("Insufficient time for approach and the planned path.")
        if not controller.recovering:
            phase = target
        name = startup.phase_name(phase)
        if current and name == "orbit":
            angle = math.degrees(math.atan2(current.position[2] - center[1], current.position[0] - center[0]))
            if previous_angle is not None:
                result["measured_sweep_deg"] += _angle_delta(angle, previous_angle)
            previous_angle = angle
        measured = (*current.position, current.yaw) if current else (None,) * 4
        errors = (error, abs(_angle_delta(ref.yaw_deg, current.yaw))) if current else (None, None)
        record.log(
            "flight",
            now,
            now - start,
            name,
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
            speed_scale,
            action,
        )
        if abs(result["measured_sweep_deg"]) >= full_sweep or phase >= startup.duration:
            result["reference_completed"] = True
            return None
        return command

    drone.rc_feedback(sample, on_dispatch_timed=record.dispatched, flight_deadline=deadline,
                      max_lateness_s=RC_MAX_LATENESS_S)


def _save(path, value):
    temp = path.with_suffix(".tmp")
    temp.write_text(json.dumps(value, indent=2, allow_nan=False), encoding="utf-8")
    temp.replace(path)


def _record_on_ground(sampler, record, result, seconds):
    """Keep recording video and poses while the operator moves the drone by hand. Sends no RC."""
    print(f"Recording for {seconds:g} s with motors stopped. Space or Esc ends it.")
    end = monotonic() + seconds
    while monotonic() < end:
        if _operator_key() == "abort":
            result["termination"] = "recording_stopped"
            return
        if record.errors:
            raise RuntimeError(str(record.errors))
        sampler.latest()  # Raises if the video thread stopped.
        sleep(0.05)
    result["termination"] = "recording_finished"


def _session(drone, tracker, record, result, fly):
    queried = drone.status()["battery_percent"]
    if queried < result["required_battery"]:
        raise RuntimeError("Insufficient battery for planned flight and reserve.")
    if not fly:
        with drone.camera() as reader, VideoFrameSampler(reader, on_frame=record.observe) as sampler:
            _ground(drone, tracker, sampler, record, result)
            if result["mode"] == "record":
                _record_on_ground(sampler, record, result, result["record_seconds"])
        result.setdefault("termination", "ground_check")
        return

    def prepare(sampler):
        nonlocal ground, video
        video = sampler
        ground = _ground(drone, tracker, sampler, record, result)
        _save(record.output / "preflight.json", result)
        print(json.dumps(result, indent=2))
        flight = result["flight_settings"]
        low, high = flight["y_bounds_m"]
        orbits = ", ".join(f"{h:.3f}" for h in flight["heights_y_m"])
        print(f"Motive Y (m): launch {ground.position[1]:.3f}, orbit {orbits}, "
              f"allowed {low:.3f} to {high:.3f}")
        path = f"{len(flight['arcs'])} missing arcs" if flight.get("arcs") else f"{len(flight['heights_y_m'])} orbit(s)"
        print(f"PHYSICAL FLIGHT: {path}, {result['strategy']} speed, about {result['orbit_seconds']:.0f} s plus approach. "
              f"Horizontal response: {result['response_source']}.")
        if result["accept_takeoff_drift"]:
            print(f"--accept-takeoff-drift: no RC and no predicted-touchdown LAND for up to "
                  f"{DRIFT_TAKEOFF_TIMEOUT_S:g} s; LAND only at the volume bounds. A descent then travels "
                  "up to about 0.5 m further: keep that floor beyond every bound free and at the same level.")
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
        if (math.dist(ground.position, approved.position) > .02
                or abs(_angle_delta(ground.yaw, approved.yaw)) > 3):
            raise RuntimeError("Ground pose changed; repeat preflight")
        _launch(result["settings"], ground, result)
        if video.latest() is None or monotonic() - record.last_saved > 0.5 or record.errors or record.log_drops:
            raise RuntimeError("Recording not ready at takeoff.")
        result["takeoff_requested_at"] = monotonic()
        record.event("takeoff_requested")
        o = result["flight_settings"]
        ascent_options = o | {"y_bounds_m": [ground.position[1] - .02, o["y_bounds_m"][1]]}
        takeoff_history = OrbitTakeoffHistory(
            ground, started_at=result["takeoff_requested_at"], nose_axis=o.get("nose_axis", "+X"),
            validate_ascent=lambda p: check_volume(ascent_options, p, phase="takeoff"),
            validate_airborne=lambda p: check_volume(o, p, phase="after takeoff"))

    def during_takeoff():
        check_operator(drone)
        status = drone.telemetry_status()
        record.sdk_state(status)
        _battery(status, result["min_battery"])
        snapshot = tracker.latest_status
        now = monotonic()
        if now >= result["takeoff_requested_at"] + min(_takeoff_timeout(result), result["flight_budget_s"]):
            raise TimeoutError("Takeoff supervision deadline reached")
        pose = takeoff_history.observe(snapshot, now)
        if abs(_angle_delta(pose.yaw, ground.yaw)) > 20:
            raise RuntimeError("Unexpected yaw change during takeoff")
        # No RC is possible before the late takeoff reply: LAND as soon as the drift endangers the volume.
        estimate = takeoff_history.history.estimate(now)
        if estimate is not None and not result.get("accept_takeoff_drift"):
            check_touchdown(result["flight_settings"], estimate.position_xyz_m, estimate.velocity_xyz_m_s,
                            ground.position[1])

    ground = video = takeoff_history = None
    # DJITelloPy normally prints each RC packet synchronously.
    logger = logging.getLogger("djitellopy")
    level = logger.level
    logger.setLevel(logging.WARNING)
    try:
        with drone.video_flight(
            prepare_video=prepare, before_takeoff=authorize, on_frame=record.observe,
            require_landing_confirmation=True, during_takeoff=during_takeoff
        ):
            result["control_start"] = monotonic()
            try:
                _control(drone, tracker, record, result, ground, takeoff_history)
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


def acquire(output, *, config, fly, accept_takeoff_drift=False, record_seconds=0, strategy="baseline",
            heights=None, recapture=None):
    drone_options = load_drone_config(config)
    result = plan(config, physical=True, strategy=strategy, heights=heights, recapture=recapture) if fly else {
        "body": load_optitrack_config(config)["rigid_body_id"],
        "required_battery": drone_options["min_battery"],
    }
    result["accept_takeoff_drift"] = accept_takeoff_drift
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
    duration = result["settings"]["max_flight_seconds"] if fly else 10 + record_seconds
    if shutil.disk_usage(output).free < (100 * 2**20 + duration * 30 * 300 * 1024):
        raise OSError("Insufficient free space for recording.")
    result.update(
        synthetic=False, mode="flight" if fly else "record" if record_seconds else "ground", landing_confirmed=False, reference_completed=False
    )
    if record_seconds:
        result["record_seconds"] = record_seconds
    _save(output / "plan.json", result)
    record = None
    drone_options["min_battery"] = result["required_battery"]
    try:
        with (
            drone_wifi(config),
            OptiTrackDriver(**load_optitrack_config(config)) as tracker,
            # Ground checks send no RC and may run without orbit settings: keep the driver default.
            TelloDriver(**drone_options, **({"rc_limit": result["rc_limit"]} if fly else {})) as drone,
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
        from scripts.reconstruction.analyze_physical_orbit import analyze

        calibration = config.parent / "data/camera_calibration/calibration.json"
        try:
            result.update(analyze(output, output / "analysis",
                                  calibration=calibration if calibration.is_file() else None))
        except (OSError, ValueError, RuntimeError, ImportError, csv.Error) as exc:
            result["analysis_error"] = repr(exc)
        _save(output / "result.json", result)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, allow_abbrev=False)
    parser.add_argument("mode", choices=("plan", "preflight", "record", "fly"), nargs="?", default="plan")
    parser.add_argument("output", type=Path, nargs="?")
    parser.add_argument("--config", type=Path, default=ROOT / "config.yaml")
    parser.add_argument("--physical", action="store_true", help="Allow real hardware access.")
    parser.add_argument("--accept-takeoff-drift", action="store_true",
                        help="Wait up to 15 s for the takeoff ACK and skip the predicted-touchdown LAND. "
                             "Requires free floor well beyond the volume bounds.")
    parser.add_argument("--strategy", choices=STRATEGIES, default="baseline",
                        help="improved: slow the reference while tracking, heading or sharpness is poor.")
    parser.add_argument("--heights", type=float, nargs="+", metavar="M",
                        help="Flight heights of this session instead of the configured ones.")
    parser.add_argument("--recapture", type=Path, metavar="SUMMARY",
                        help="Fly only the missing_views of an earlier analysis summary.json.")
    parser.add_argument("--seconds", type=float, default=60.0, help="Recording time of the record mode (5 to 120).")
    args = parser.parse_args(argv)
    flight = dict(strategy=args.strategy, heights=args.heights, recapture=args.recapture)
    if args.mode == "plan":
        print(json.dumps(plan(args.config, **flight), indent=2))
        return
    if not args.physical:
        parser.error("Hardware access requires --physical.")
    output = args.output or ROOT / "tmp" / f"orbit-{args.mode}-{datetime.now():%Y%m%d-%H%M%S-%f}"
    print(f"Session: {output}")
    if args.accept_takeoff_drift and args.mode != "fly":
        parser.error("--accept-takeoff-drift applies to fly only.")
    if args.mode != "fly" and (args.strategy != "baseline" or args.heights or args.recapture):
        parser.error("--strategy, --heights and --recapture apply to plan and fly.")
    if not 5 <= args.seconds <= 120:
        parser.error("--seconds must be between 5 and 120: the Tello overheats on the ground without airflow.")
    result = acquire(output, config=args.config, fly=args.mode == "fly", accept_takeoff_drift=args.accept_takeoff_drift,
                     record_seconds=args.seconds if args.mode == "record" else 0, **flight)
    print(json.dumps(result, indent=2))
    if warning := result.get("geometry_warning") or result.get("error"):
        print(warning)
    if "error" in result or "analysis_error" in result:
        raise SystemExit(1)


if __name__ == "__main__":
    main()

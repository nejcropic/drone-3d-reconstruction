"""Sprejemni test OptiTrack/NatNet poze brez povezovanja ali krmiljenja drona."""

import argparse
import csv
import json
import math
import statistics
import sys
import time
from datetime import datetime, timezone
from pathlib import Path

from NatNetClient import NatNetClient

try:
    import msvcrt
except ImportError:
    msvcrt = None


# Pragovi so projektna sprejemna merila, ne specifikacija proizvajalca.
MAX_INVALID_PERCENT = 0.1
MAX_VALID_GAP_MS = 50.0
MAX_POSE_AGE_P99_MS = 25.0
MAX_STATIC_POSITION_RANGE_MM = 5.0
MAX_STATIC_YAW_RANGE_DEG = 1.0
MAX_DYNAMIC_YAW_STEP_DEG = 5.0
MAX_RETURN_POSITION_MM = 10.0
MAX_RETURN_YAW_DEG = 1.0
MIN_STATIC_DURATION_S = 60.0


args = None
session_started_at = None
measurement_started_at = None
measurement_ended_at = None
accepting_events = False

last_packet_time = None
last_valid_pose_time = None
last_valid_position = None
last_valid_rotation = None
last_valid_yaw_deg = None
tracking_valid = False

current_frame_number = None
previous_global_frame_number = None
global_frame_count = 0
missing_global_frames = 0
target_callback_count = 0
valid_callback_count = 0
invalid_callback_count = 0

raw_rows = []
valid_samples = []
valid_gaps_ms = []
pose_ages_ms = []
loss_intervals_ms = []
active_loss_started_at = None
dynamic_yaw_jumps = []
dynamic_position_jumps = []


CSV_FIELDS = [
    "timestamp_utc",
    "session_elapsed_s",
    "measurement_elapsed_s",
    "phase",
    "label",
    "event_type",
    "frame_number",
    "rigid_body_id",
    "reported_tracking_valid",
    "tracking_valid",
    "invalid_reason",
    "x_m",
    "y_m",
    "z_m",
    "qx",
    "qy",
    "qz",
    "qw",
    "yaw_deg",
    "last_valid_x_m",
    "last_valid_y_m",
    "last_valid_z_m",
    "last_valid_yaw_deg",
    "last_packet_elapsed_s",
    "last_valid_pose_elapsed_s",
    "packet_age_ms",
    "valid_pose_age_ms",
    "valid_pose_gap_ms",
    "yaw_step_deg",
    "position_step_mm",
]


def quaternion_to_yaw_y_up(rotation):
    """Quaternion (qx, qy, qz, qw) pretvori v yaw okoli Motive Y-osi."""
    qx, qy, qz, qw = rotation
    numerator = 2.0 * (qw * qy + qx * qz)
    denominator = 1.0 - 2.0 * (qy * qy + qz * qz)
    return math.degrees(math.atan2(numerator, denominator))


def wrap_degrees(angle_deg):
    """Vrne najkrajšo kotno razliko na intervalu [-180°, +180°)."""
    return (angle_deg + 180.0) % 360.0 - 180.0


def percentile(values, requested_percentile):
    """Linearni percentil brez dodatnih odvisnosti, npr. NumPy."""
    if not values:
        return None

    ordered = sorted(values)
    location = (len(ordered) - 1) * requested_percentile / 100.0
    lower_index = math.floor(location)
    upper_index = math.ceil(location)

    if lower_index == upper_index:
        return ordered[lower_index]

    weight = location - lower_index
    return ordered[lower_index] * (1.0 - weight) + ordered[upper_index] * weight


def circular_statistics(angles_deg):
    """Krožna statistika pravilno obravnava tudi prehod čez ±180°."""
    if not angles_deg:
        return None

    sine_mean = statistics.fmean(math.sin(math.radians(a)) for a in angles_deg)
    cosine_mean = statistics.fmean(math.cos(math.radians(a)) for a in angles_deg)
    mean_deg = math.degrees(math.atan2(sine_mean, cosine_mean))
    resultant = min(1.0, math.hypot(sine_mean, cosine_mean))
    centered = [wrap_degrees(angle - mean_deg) for angle in angles_deg]

    if resultant <= 0.0:
        std_deg = None
    else:
        std_deg = math.degrees(math.sqrt(max(0.0, -2.0 * math.log(resultant))))

    return {
        "mean_deg": mean_deg,
        "std_deg": std_deg,
        "range_deg": max(centered) - min(centered),
        "resultant_length": resultant,
    }


def session_elapsed(now):
    if session_started_at is None:
        return None
    return now - session_started_at


def measurement_elapsed(now):
    if measurement_started_at is None:
        return None
    return now - measurement_started_at


def make_row(now, event_type):
    """Pripravi vrstico; manjkajoče surove meritve vedno ostanejo prazne."""
    row = {field: None for field in CSV_FIELDS}
    row.update(
        {
            "timestamp_utc": datetime.now(timezone.utc).isoformat(),
            "session_elapsed_s": session_elapsed(now),
            "measurement_elapsed_s": measurement_elapsed(now),
            "phase": args.mode,
            "label": args.label,
            "event_type": event_type,
            "frame_number": current_frame_number,
            "tracking_valid": int(tracking_valid),
        }
    )

    if last_packet_time is not None:
        row["last_packet_elapsed_s"] = session_elapsed(last_packet_time)
        row["packet_age_ms"] = max(0.0, now - last_packet_time) * 1000.0

    if last_valid_pose_time is not None:
        row["last_valid_pose_elapsed_s"] = session_elapsed(last_valid_pose_time)
        row["valid_pose_age_ms"] = max(0.0, now - last_valid_pose_time) * 1000.0

    if last_valid_position is not None:
        row["last_valid_x_m"], row["last_valid_y_m"], row["last_valid_z_m"] = (
            last_valid_position
        )
        row["last_valid_yaw_deg"] = last_valid_yaw_deg

    return row


def receive_new_frame(data):
    """Globalni callback je potrjen v obstoječem tello_pose_test_minimal.py."""
    global last_packet_time
    global current_frame_number
    global previous_global_frame_number
    global global_frame_count
    global missing_global_frames

    if not accepting_events:
        return

    now = time.perf_counter()
    last_packet_time = now
    global_frame_count += 1

    frame_number = None
    if isinstance(data, dict):
        frame_number = data.get("frameNumber", data.get("frame_number"))

    if isinstance(frame_number, int) and not isinstance(frame_number, bool):
        current_frame_number = frame_number

        if (
            measurement_started_at is not None
            and previous_global_frame_number is not None
            and frame_number > previous_global_frame_number + 1
        ):
            missing_global_frames += frame_number - previous_global_frame_number - 1

        previous_global_frame_number = frame_number
    else:
        # Številke okvirja ne izmišljamo, kadar je callback ne poda.
        current_frame_number = None

    if measurement_started_at is None:
        return

    if last_valid_pose_time is not None:
        pose_ages_ms.append(max(0.0, now - last_valid_pose_time) * 1000.0)

    raw_rows.append(make_row(now, "natnet_frame"))


def receive_rigid_body_frame(
    rigid_body_id,
    position,
    rotation,
    is_tracking_valid,
):
    """Ohrani dejanski štiriargumentni podpis delujočega pose testa."""
    global measurement_started_at
    global last_packet_time
    global last_valid_pose_time
    global last_valid_position
    global last_valid_rotation
    global last_valid_yaw_deg
    global tracking_valid
    global target_callback_count
    global valid_callback_count
    global invalid_callback_count
    global active_loss_started_at

    if not accepting_events or rigid_body_id != args.rigid_body_id:
        return

    now = time.perf_counter()

    # Če globalnega frame callbacka ni, je dosegljiv samo čas RB callbacka.
    if global_frame_count == 0:
        last_packet_time = now

    reported_valid = bool(is_tracking_valid)
    current_position = None
    current_rotation = None
    invalid_reason = None

    if reported_valid:
        try:
            current_position = tuple(float(value) for value in position)
            current_rotation = tuple(float(value) for value in rotation)

            if len(current_position) != 3 or len(current_rotation) != 4:
                raise ValueError("napačno število komponent poze")
            if not all(math.isfinite(value) for value in current_position):
                raise ValueError("položaj vsebuje NaN ali neskončnost")
            if not all(math.isfinite(value) for value in current_rotation):
                raise ValueError("quaternion vsebuje NaN ali neskončnost")
        except (TypeError, ValueError) as error:
            invalid_reason = str(error)
            current_position = None
            current_rotation = None
    else:
        invalid_reason = "tracking_valid=False"

    effective_valid = reported_valid and current_position is not None
    tracking_valid = effective_valid

    # Sprejemno merjenje začnemo s prvo dejansko veljavno pozo.
    if measurement_started_at is None:
        if not effective_valid:
            return
        measurement_started_at = now

    target_callback_count += 1
    gap_ms = None
    yaw_step_deg = None
    position_step_mm = None

    if effective_valid:
        current_yaw_deg = quaternion_to_yaw_y_up(current_rotation)

        if last_valid_pose_time is not None:
            gap_ms = (now - last_valid_pose_time) * 1000.0
            valid_gaps_ms.append(gap_ms)
            yaw_step_deg = wrap_degrees(current_yaw_deg - last_valid_yaw_deg)
            position_step_mm = math.dist(current_position, last_valid_position) * 1000.0

            # Po dolgi prekinitvi se objekt lahko resnično premakne ali obrne.
            if args.mode == "dynamic" and gap_ms <= MAX_VALID_GAP_MS:
                if abs(yaw_step_deg) > MAX_DYNAMIC_YAW_STEP_DEG:
                    dynamic_yaw_jumps.append(
                        {
                            "measurement_elapsed_s": measurement_elapsed(now),
                            "yaw_step_deg": yaw_step_deg,
                            "valid_gap_ms": gap_ms,
                        }
                    )

                if gap_ms > 0.0:
                    speed_mps = position_step_mm / gap_ms
                    if speed_mps > args.max_hand_speed:
                        dynamic_position_jumps.append(
                            {
                                "measurement_elapsed_s": measurement_elapsed(now),
                                "step_mm": position_step_mm,
                                "speed_mps": speed_mps,
                                "valid_gap_ms": gap_ms,
                            }
                        )

        if active_loss_started_at is not None:
            loss_intervals_ms.append((now - active_loss_started_at) * 1000.0)
            active_loss_started_at = None

        last_valid_position = current_position
        last_valid_rotation = current_rotation
        last_valid_yaw_deg = current_yaw_deg
        last_valid_pose_time = now
        valid_callback_count += 1
        valid_samples.append((now, current_position, current_yaw_deg))
    else:
        invalid_callback_count += 1
        if active_loss_started_at is None:
            active_loss_started_at = now

    row = make_row(now, "rigid_body")
    row.update(
        {
            "rigid_body_id": rigid_body_id,
            "reported_tracking_valid": int(reported_valid),
            "tracking_valid": int(effective_valid),
            "invalid_reason": invalid_reason,
            "valid_pose_gap_ms": gap_ms,
            "yaw_step_deg": yaw_step_deg,
            "position_step_mm": position_step_mm,
        }
    )

    if effective_valid:
        row["x_m"], row["y_m"], row["z_m"] = current_position
        row["qx"], row["qy"], row["qz"], row["qw"] = current_rotation
        row["yaw_deg"] = current_yaw_deg

    raw_rows.append(row)


def mean_position(samples):
    return tuple(
        statistics.fmean(position[index] for _, position, _ in samples)
        for index in range(3)
    )


def return_to_start_statistics():
    """Primerja povprečje prvih in zadnjih dveh sekund veljavnih poz."""
    if len(valid_samples) < 2:
        return None

    first_time = valid_samples[0][0]
    last_time = valid_samples[-1][0]

    if last_time - first_time < 2.0 * args.reference_window:
        return None

    initial = [sample for sample in valid_samples if sample[0] <= first_time + args.reference_window]
    final = [sample for sample in valid_samples if sample[0] >= last_time - args.reference_window]

    if not initial or not final:
        return None

    initial_position = mean_position(initial)
    final_position = mean_position(final)
    initial_yaw = circular_statistics([sample[2] for sample in initial])["mean_deg"]
    final_yaw = circular_statistics([sample[2] for sample in final])["mean_deg"]

    return {
        "reference_window_s": args.reference_window,
        "initial_position_m": initial_position,
        "final_position_m": final_position,
        "position_error_mm": math.dist(initial_position, final_position) * 1000.0,
        "initial_yaw_deg": initial_yaw,
        "final_yaw_deg": final_yaw,
        "yaw_error_deg": abs(wrap_degrees(final_yaw - initial_yaw)),
    }


def add_check(checks, name, value, limit, comparison, unit=""):
    if value is None:
        result = "UNAVAILABLE"
    elif comparison == "<":
        result = "PASS" if value < limit else "FAIL"
    elif comparison == "<=":
        result = "PASS" if value <= limit else "FAIL"
    elif comparison == ">=":
        result = "PASS" if value >= limit else "FAIL"
    else:
        raise ValueError("Nepodprt operator sprejemnega merila.")

    checks.append(
        {
            "name": name,
            "value": value,
            "limit": limit,
            "comparison": comparison,
            "unit": unit,
            "result": result,
        }
    )


def build_summary():
    duration_s = (
        measurement_ended_at - measurement_started_at
        if measurement_started_at is not None
        else 0.0
    )

    observed_gaps = list(valid_gaps_ms)
    if last_valid_pose_time is not None:
        observed_gaps.append((measurement_ended_at - last_valid_pose_time) * 1000.0)

    recorded_loss_intervals = list(loss_intervals_ms)
    if active_loss_started_at is not None:
        recorded_loss_intervals.append(
            (measurement_ended_at - active_loss_started_at) * 1000.0
        )

    invalid_percent = (
        100.0 * invalid_callback_count / target_callback_count
        if target_callback_count
        else None
    )

    axes = {}
    for index, axis in enumerate(("x", "y", "z")):
        values = [position[index] for _, position, _ in valid_samples]
        if values:
            axes[axis] = {
                "mean_m": statistics.fmean(values),
                "std_mm": statistics.pstdev(values) * 1000.0,
                "range_mm": (max(values) - min(values)) * 1000.0,
            }
        else:
            axes[axis] = {"mean_m": None, "std_mm": None, "range_mm": None}

    yaw_stats = circular_statistics([sample[2] for sample in valid_samples])
    return_stats = return_to_start_statistics() if args.mode == "dynamic" else None
    p95_age_ms = percentile(pose_ages_ms, 95.0) if global_frame_count else None
    p99_age_ms = percentile(pose_ages_ms, 99.0) if global_frame_count else None
    max_gap_ms = max(observed_gaps) if observed_gaps else None

    checks = []
    if args.mode == "static":
        add_check(checks, "Trajanje statične meritve", duration_s, MIN_STATIC_DURATION_S, ">=", "s")

    add_check(checks, "Delež neveljavnih RB callbackov", invalid_percent, MAX_INVALID_PERCENT, "<", "%")
    add_check(checks, "Najdaljši interval brez veljavne poze", max_gap_ms, MAX_VALID_GAP_MS, "<=", "ms")
    add_check(checks, "P99 starosti veljavne poze", p99_age_ms, MAX_POSE_AGE_P99_MS, "<", "ms")

    if args.mode == "static":
        for axis in ("x", "y", "z"):
            add_check(
                checks,
                f"Razpon položaja {axis.upper()}",
                axes[axis]["range_mm"],
                MAX_STATIC_POSITION_RANGE_MM,
                "<=",
                "mm",
            )
        add_check(
            checks,
            "Razpon yaw",
            yaw_stats["range_deg"] if yaw_stats else None,
            MAX_STATIC_YAW_RANGE_DEG,
            "<=",
            "deg",
        )
    else:
        add_check(checks, "Lažni yaw skoki", len(dynamic_yaw_jumps), 0, "<=", "")
        add_check(checks, "Nerealistični pozicijski skoki", len(dynamic_position_jumps), 0, "<=", "")
        add_check(
            checks,
            "Vrnitev na začetni položaj",
            return_stats["position_error_mm"] if return_stats else None,
            MAX_RETURN_POSITION_MM,
            "<=",
            "mm",
        )
        add_check(
            checks,
            "Vrnitev na začetni yaw",
            return_stats["yaw_error_deg"] if return_stats else None,
            MAX_RETURN_YAW_DEG,
            "<=",
            "deg",
        )

    if not valid_samples or any(check["result"] == "FAIL" for check in checks):
        overall_result = "FAIL"
    elif any(check["result"] == "UNAVAILABLE" for check in checks):
        overall_result = "INCOMPLETE"
    else:
        overall_result = "PASS"

    return {
        "result": overall_result,
        "phase": args.mode,
        "label": args.label,
        "rigid_body_id": args.rigid_body_id,
        "duration_s": duration_s,
        "target_callback_count": target_callback_count,
        "valid_callback_count": valid_callback_count,
        "invalid_callback_count": invalid_callback_count,
        "invalid_percent": invalid_percent,
        "global_frame_callback_count": global_frame_count,
        "global_frame_callback_available": global_frame_count > 0,
        "global_frame_number_available": previous_global_frame_number is not None,
        "frame_number_source": (
            "zadnja številka, opažena v globalnem new_frame_listener callbacku"
            if previous_global_frame_number is not None
            else "ni na voljo"
        ),
        "missing_global_frame_numbers": missing_global_frames,
        "packet_timestamp_source": (
            "globalni dekodirani NatNet/MoCap frame callback"
            if global_frame_count > 0
            else "samo callback izbranega rigid bodyja; globalni packet čas ni na voljo"
        ),
        "max_valid_pose_gap_ms": max_gap_ms,
        "valid_pose_gap_p95_ms": percentile(valid_gaps_ms, 95.0),
        "valid_pose_gap_p99_ms": percentile(valid_gaps_ms, 99.0),
        "pose_age_sample_count": len(pose_ages_ms),
        "pose_age_p95_ms": p95_age_ms,
        "pose_age_p99_ms": p99_age_ms,
        "loss_intervals_ms": recorded_loss_intervals,
        "axes": axes,
        "yaw": yaw_stats,
        "dynamic_yaw_jumps": dynamic_yaw_jumps,
        "dynamic_position_jumps": dynamic_position_jumps,
        "max_hand_speed_mps": args.max_hand_speed,
        "return_to_start": return_stats,
        "checks": checks,
        "notes": [
            "Delež neveljavnih okvirjev se nanaša samo na callbacke izbranega rigid bodyja.",
            "Okvir brez rigid-body callbacka razkrije interval brez veljavne poze.",
            "new_frame_listener potrjuje dekodiran MoCap okvir, ne posameznega surovega UDP paketa.",
            "Frame številka je zadnja globalno opažena; vrstni red callbackov jo lahko zamakne za okvir.",
            "P95/P99 starosti poze se merita na vseh globalnih frame callbackih, ne na terminalskem izpisu.",
        ],
    }


def resolve_output_paths(output_argument):
    raw_path = Path(output_argument)
    if raw_path.suffix.lower() != ".csv":
        raw_path = raw_path.with_suffix(".csv")
    summary_path = raw_path.with_name(raw_path.stem + "_summary.json")
    return raw_path, summary_path


def save_results(summary):
    raw_path, summary_path = resolve_output_paths(args.output)
    raw_path.parent.mkdir(parents=True, exist_ok=True)

    with raw_path.open("w", encoding="utf-8-sig", newline="") as csv_file:
        writer = csv.DictWriter(csv_file, fieldnames=CSV_FIELDS)
        writer.writeheader()
        writer.writerows(raw_rows)

    with summary_path.open("w", encoding="utf-8") as json_file:
        json.dump(summary, json_file, ensure_ascii=False, indent=2)
        json_file.write("\n")

    return raw_path, summary_path


def format_value(value, unit):
    if value is None:
        return "N/A"
    if isinstance(value, int):
        return f"{value} {unit}".strip()
    return f"{value:.3f} {unit}".strip()


def print_status():
    now = time.perf_counter()
    packet_age_ms = (
        max(0.0, now - last_packet_time) * 1000.0
        if last_packet_time is not None
        else None
    )
    pose_age_ms = (
        max(0.0, now - last_valid_pose_time) * 1000.0
        if last_valid_pose_time is not None
        else None
    )
    frame_text = str(current_frame_number) if current_frame_number is not None else "N/A"

    if last_valid_position is None:
        packet_text = format_value(packet_age_ms, "ms")
        print(f"WAITING | RB={args.rigid_body_id} | frame={frame_text} | packet_age={packet_text}")
        return

    x, y, z = last_valid_position
    state = "TRACKED" if tracking_valid and pose_age_ms <= MAX_VALID_GAP_MS else "LOST"
    elapsed = measurement_elapsed(now)

    print(
        f"{state:<7} | t={elapsed:6.1f}/{args.duration:.1f} s "
        f"| frame={frame_text} "
        f"| x={x:+.4f} y={y:+.4f} z={z:+.4f} m "
        f"| yaw={last_valid_yaw_deg:+7.2f} deg "
        f"| pose_age={format_value(pose_age_ms, 'ms')} "
        f"| packet_age={format_value(packet_age_ms, 'ms')} "
        f"| invalid={invalid_callback_count}"
    )


def print_summary(summary, raw_path, summary_path):
    print("\n" + "=" * 72)
    print(f"SPREJEMNI TEST: {summary['result']} | faza={args.mode} | oznaka={args.label}")
    print(
        f"Trajanje={summary['duration_s']:.2f} s | "
        f"veljavni={valid_callback_count} | neveljavni={invalid_callback_count} | "
        f"globalni frame callbacki={global_frame_count}"
    )

    for axis in ("x", "y", "z"):
        axis_stats = summary["axes"][axis]
        print(
            f"{axis.upper()}: povprečje={format_value(axis_stats['mean_m'], 'm')} | "
            f"std={format_value(axis_stats['std_mm'], 'mm')} | "
            f"razpon={format_value(axis_stats['range_mm'], 'mm')}"
        )

    if summary["yaw"] is not None:
        print(
            f"YAW: povprečje={format_value(summary['yaw']['mean_deg'], 'deg')} | "
            f"krožni std={format_value(summary['yaw']['std_deg'], 'deg')} | "
            f"razpon={format_value(summary['yaw']['range_deg'], 'deg')}"
        )

    print(
        f"P95 age={format_value(summary['pose_age_p95_ms'], 'ms')} | "
        f"P99 age={format_value(summary['pose_age_p99_ms'], 'ms')} | "
        f"max valid gap={format_value(summary['max_valid_pose_gap_ms'], 'ms')}"
    )

    if not summary["global_frame_callback_available"]:
        print(
            "OPOZORILO: globalni frame callback ni bil izveden. "
            "P95/P99 starosti poze zato nista merljiva; preveri new_frame_listener."
        )

    print("\nPosamezna merila:")
    for check in summary["checks"]:
        value = format_value(check["value"], check["unit"])
        limit = format_value(check["limit"], check["unit"])
        print(f"  {check['result']:<11} {check['name']}: {value} {check['comparison']} {limit}")

    if summary["loss_intervals_ms"]:
        print(
            "Izgube trackinga [ms]: "
            + ", ".join(f"{value:.1f}" for value in summary["loss_intervals_ms"])
        )

    print(f"\nSurovi dogodki CSV: {raw_path.resolve()}")
    print(f"Povzetek JSON:     {summary_path.resolve()}")
    print("=" * 72)


def parse_args():
    parser = argparse.ArgumentParser(
        description="Sprejemni OptiTrack/NatNet pose test brez upravljanja drona."
    )
    parser.add_argument("--server-ip", default="127.0.0.1")
    parser.add_argument("--client-ip", default="127.0.0.1")
    parser.add_argument("--unicast", action="store_true")
    parser.add_argument("--rigid-body-id", type=int, default=1)
    parser.add_argument("--duration", type=float, default=65.0)
    parser.add_argument("--output", default="pose_acceptance.csv")
    parser.add_argument("--mode", choices=("static", "dynamic"), default="static")
    parser.add_argument("--label", default="osnovna_meritev")
    parser.add_argument("--print-hz", type=float, default=8.0)
    parser.add_argument("--startup-timeout", type=float, default=15.0)
    parser.add_argument("--max-hand-speed", type=float, default=1.5)
    parser.add_argument("--reference-window", type=float, default=2.0)
    parsed = parser.parse_args()

    if parsed.rigid_body_id < 0:
        parser.error("--rigid-body-id mora biti 0 ali pozitivno celo število.")
    if parsed.duration <= 0.0:
        parser.error("--duration mora biti pozitiven.")
    if parsed.print_hz <= 0.0:
        parser.error("--print-hz mora biti pozitiven.")
    if parsed.startup_timeout <= 0.0:
        parser.error("--startup-timeout mora biti pozitiven.")
    if parsed.max_hand_speed <= 0.0:
        parser.error("--max-hand-speed mora biti pozitiven.")
    if parsed.reference_window <= 0.0:
        parser.error("--reference-window mora biti pozitiven.")

    return parsed


def quit_requested():
    if msvcrt is None or not msvcrt.kbhit():
        return False
    return msvcrt.getwch().lower() == "q"


def main():
    global args
    global session_started_at
    global measurement_ended_at
    global accepting_events

    args = parse_args()
    client = NatNetClient()

    # Enaka inicializacija kot v preverjenem tello_pose_test.py.
    client.set_server_address(args.server_ip)
    client.set_client_address(args.client_ip)
    client.set_use_multicast(not args.unicast)

    set_print_level = getattr(client, "set_print_level", None)
    if callable(set_print_level):
        set_print_level(0)

    client.rigid_body_listener = receive_rigid_body_frame

    # Listener je potrjen v tello_pose_test_minimal.py; ne ustvarjamo ga na slepo.
    if hasattr(client, "new_frame_listener"):
        client.new_frame_listener = receive_new_frame
    else:
        print("OPOZORILO: NatNetClient ne ponuja new_frame_listener.")

    print("Zaganjam OptiTrack/NatNet sprejemni test poze.")
    print("Skripta NE upravlja drona. Prekinitev: Ctrl+C ali tipka q.")
    print(
        f"Server={args.server_ip} | client={args.client_ip} | "
        f"unicast={args.unicast} | rigid_body_id={args.rigid_body_id}"
    )
    print(f"Faza={args.mode} | oznaka={args.label} | trajanje={args.duration:.1f} s")

    session_started_at = time.perf_counter()
    accepting_events = True

    if client.run() is False:
        accepting_events = False
        print("NatNet klienta ni bilo mogoče zagnati.")
        return 2

    print_period = 1.0 / args.print_hz
    interrupted = False

    try:
        while True:
            now = time.perf_counter()

            if measurement_started_at is not None:
                if now - measurement_started_at >= args.duration:
                    break
            elif now - session_started_at >= args.startup_timeout:
                print("\nPrva veljavna rigid-body poza ni prispela pred timeoutom.")
                break

            if quit_requested():
                interrupted = True
                print("\nUporabnik je zahteval predčasno zaustavitev.")
                break

            print_status()
            time.sleep(print_period)

    except KeyboardInterrupt:
        interrupted = True
        print("\nPrejeto Ctrl+C; shranjujem do zdaj izmerjene podatke.")

    finally:
        measurement_ended_at = time.perf_counter()
        accepting_events = False
        shutdown = getattr(client, "shutdown", None)
        if callable(shutdown):
            shutdown()

    summary = build_summary()
    summary["interrupted"] = interrupted
    raw_path, summary_path = save_results(summary)
    print_summary(summary, raw_path, summary_path)

    return 0 if summary["result"] == "PASS" else 1


if __name__ == "__main__":
    sys.exit(main())

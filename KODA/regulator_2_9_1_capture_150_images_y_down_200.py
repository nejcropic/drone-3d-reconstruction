"""DJI Tello + OptiTrack 2.9.0: preverjeni 2.8.6 orbit + avtomatski capture 150 slik.

Namen te veje je izolirati horizontalno zaprto zanko od step/return/capture
heuristik iz 2.6.x. Referenca X/Z med celotnim eksperimentom ostane nespremenjena.

Privzeti horizontalni regulator:
    ux = Kp_x * ex - Kd_x * vx
    uz = Kp_z * ez - Kd_z * vz

Način PDBIAS doda leaky/bounded bias estimator:
    bx += (gamma_x * ex - leak * bx) * dt
    bz += (gamma_z * ez - leak * bz) * dt

Preverjeni deli 2.6.x ostanejo: NatNet, filtriranje hitrosti, stabilen zajem
reference, empirična yaw-aware 2x2 preslikava, konservativni yaw-hold
in safety/landing logika. Y je čist PD z asimetričnim effort->RC scale.

2.9.0 NE spreminja regulatorjev. Doda le Tello video stream, capture scheduler
po dejanskem OptiTrack kotnem napredku, RAM buffer in per-flight mapo za
COLMAP / Gaussian Splatting slike. JPEG zapis se izvede šele po pristanku.
"""

import argparse
import csv
from datetime import datetime
import json
import logging
import math
import os
import sys
import time

from djitellopy import Tello
from NatNetClient import NatNetClient

try:
    import cv2
except ImportError:
    cv2 = None


PROGRAM_VERSION = "2.9.1-capture-150-images-y-down-200-2026-08-26"
CONTROL_HZ = 20.0
CONTROL_PERIOD = 1.0 / CONTROL_HZ
ZERO_RC = (0, 0, 0, 0)

# 2.9.0 image capture. Regulator 2.8.6 ostane zamrznjen.
CAPTURE_BASE_DIR = r"C:\Users\lakfe\Desktop\JT_DJTELLO\Slike"
CAPTURE_TARGET_IMAGES = 150
CAPTURE_MINIMUM_DESIRED = 120
CAPTURE_STEP_DEG = 360.0 / CAPTURE_TARGET_IMAGES  # 2.4°
CAPTURE_PRINT_EVERY = 15
CAPTURE_FILENAME_QUALITY = 95
CAPTURE_MEMORY_ESTIMATE_BYTES = CAPTURE_TARGET_IMAGES * 960 * 720 * 3


# Fizično preverjena horizontalna preslikava iz 2.6.x.
# Stolpca opisujeta izmerjeni world-X/Z odziv na 1 RC enoto pri umeritvenem yaw.
LR_COLUMN = (-0.000733, +0.001878)
FB_COLUMN = (+0.001707, +0.000238)
CALIBRATION_YAW = 0.0
MIN_MAPPING_DETERMINANT = 1.0e-7

# OptiTrack / reference capture: namenoma enako kot preverjena 2.6.19+ veja.
GROUND_CAPTURE_SECONDS = 0.80
GROUND_CAPTURE_TIMEOUT = 5.0
GROUND_MAX_POSITION_RANGE = 0.012
GROUND_MAX_YAW_RANGE_DEG = 4.0
VELOCITY_FILTER_TAU_XZ = 0.20
VELOCITY_FILTER_TAU_Y = 0.10
MAX_VELOCITY_SAMPLE_GAP = 0.15
FRESH_CONTROL_POSE_AGE = 0.080
SHORT_TRACKING_GRACE_DEFAULT = 0.060
MINIMUM_STABLE_SECONDS = 0.50
TAKEOFF_CONFIRMATION_SAMPLES = 3
MAX_SETTLING_HORIZONTAL_SPEED = 0.060
MAX_SETTLING_VERTICAL_SPEED = 0.030
MAX_SETTLING_YAW_RATE_DEG_S = 4.0
MAX_REFERENCE_HORIZONTAL_RANGE = 0.012
MAX_REFERENCE_VERTICAL_RANGE = 0.010
MAX_REFERENCE_YAW_RANGE_DEG = 2.0
MAX_POSE_STEP = 0.100
MAX_POSE_STEP_INTERVAL = 0.050

# 2.7.0 nima urgent reference: slab takeoff/hover je neveljaven eksperiment,
# ne razlog, da bi sprejeli manj kakovostno referenco.
REFERENCE_TIMEOUT_SECONDS_DEFAULT = 8.0
CONTROL_ENABLE_GRACE_DEFAULT = 0.75
CONTROL_ENABLE_RAMP_DEFAULT = 0.50

# Yaw-hold: donor 2.6.21/2.6.22, brez yaw integrala.
FIXED_YAW_GAIN_DEG_PER_S_PER_RC = -0.380
KP_YAW = 0.60
KD_YAW = 0.14
YAW_RATE_FILTER_TAU = 0.20
MAX_YAW_RATE_SAMPLE_GAP = 0.15
MAX_YAW_RATE_COMMAND_DEG_S = 22.0
MAX_YAW_D_TERM_DEG_S = 6.0
MAX_YAW_RC = 60
MIN_EFFECTIVE_YAW_RC = 5
YAW_RC_SLEW_RATE = 80.0
YAW_HOLD_ACTIVATION_ERROR_DEG = 2.0
YAW_HOLD_ACTIVATION_RATE_DEG_S = 5.0
YAW_HOLD_ACTIVATION_MIN_ERROR_DEG = 1.0
YAW_HOLD_RELEASE_ERROR_DEG = 0.8
YAW_HOLD_RELEASE_RATE_DEG_S = 2.0
YAW_STARTUP_GRACE_SECONDS = 1.25
YAW_STARTUP_FORCE_ERROR_DEG = 4.0
YAW_STARTUP_MAX_RC = MIN_EFFECTIVE_YAW_RC

# 2.8.5 yaw ostane nespremenjen. 2.8.6 doda samo kratko tracking grace okno.
# Posamezen/kratek Motive rigid-body invalid frame do ~60 ms ne povzroči več takojšnjega
# RC=0 + reset vseh filtrov. Med grace oknom NE pošiljamo novega aktivnega ukaza;
# zadnji Tello RC ukaz samo ostane nedotaknjen do naslednje sveže poze.
# Če izguba traja dlje, se uporabi stara konservativna RC=0 + reset logika.
#
# 2.8.5: actual orbit-rate yaw FF ostane, vendar ga pred yaw PD močno zgladimo.
# Tau ~0.8 s odstrani hitre skoke zaradi Tello dinamike/tracking resetov, hkrati pa
# je dovolj hiter, da sledi spremembam povprečne orbitne hitrosti v ~19 s krogu.
CIRCLE_YAW_TARGET_RATE_FILTER_TAU = 0.80

# Y-regulator 2.7.1.3: čist PD brez I, GUARD-a in hard minimum UD.
# Edina control sprememba glede na 2.7.1.2 je KdY 0.30 -> 0.36.
# Y velocity filter ostane tau=0.10 s, X/Z ostaneta na tau=0.20 s.
# Razlog: 2.7.1.2 je imel dober Y položaj, vendar ~2.11 s oscilacijo,
# RMS vY zadnjih 5 s ~34 mm/s in en recovery pri hitrem vzpenjanju.
# Namen je več zgodnjega velocity damping-a brez spremembe Kp ali actuator scale.
# System-ID 2026-08-26: UD=+3 / 0.40 s je ponovljivo merljiv, UD=-3 pa
# v zgodnjem causal oknu ni povzročil merljivega spuščanja. Zato ostane
# control law simetričen, actuator effort->RC preslikava pa je asimetrična.
MAX_REQUESTED_VERTICAL_UP_SPEED = 0.120

# Vertikalna safety/recovery logika iz 2.6.x.
FAST_DESCENT_SPEED = -0.22
FAST_DESCENT_CONFIRM_SECONDS = 0.25
FAST_DESCENT_MIN_DROP = 0.045
FAST_DESCENT_MAX_RECOVERY_SECONDS = 0.45
UPWARD_DISTURBANCE_MIN_ERROR = 0.035
UPWARD_DISTURBANCE_SPEED = 0.040
UPWARD_DISTURBANCE_CONFIRM_SECONDS = 0.15
UPWARD_RECOVERY_RELEASE_SPEED = 0.015
UPWARD_RECOVERY_SOFT_SECONDS = 0.80
UPWARD_RECOVERY_MAX_SECONDS = 1.05
UPWARD_RECOVERY_MAX_RISE = 0.070
UPWARD_RECOVERY_EXTENSION_MAX_SPEED = 0.025
UPWARD_RECOVERY_EXTENSION_MIN_DECELERATION = 0.025
UPWARD_RECOVERY_EXTENSION_MAX_RISE = 0.050
UPWARD_RECOVERY_MIN_CLEARANCE = 0.12

LANDING_CONFIRM_HEIGHT = 0.16
LANDING_CONFIRM_TIMEOUT = 2.00
MIN_VALID_XZ_TEST_SECONDS = 5.0
SUMMARY_WINDOW_SECONDS = 5.0

# 2.8.3 ohrani phase-free XZ orbit 2.8.2; edina control sprememba je yaw:
# feed-forward uporablja dejansko kotno hitrost okoli centra in ima dovolj authority za hiter orbit.
# 2.8.1 je pokazal: RMS phase/path ~109 mm, radialni RMS samo ~40 mm, zato je
# phase-chasing za COLMAP/capture nepotrebno vznemirjal XZ.
# 2.8.1: večji in bistveno hitrejši krog. 2.8.0 je bil geometrijsko uporaben,
# vendar je 0.30 m @ 3 deg/s trajal ~120 s in porabil približno polovico baterije.
# Nova privzeta trajektorija cilja ~45 s/krog.
DEFAULT_CIRCLE_RADIUS = 0.50
DEFAULT_CIRCLE_ANGULAR_SPEED_DEG_S = 8.0
DEFAULT_CIRCLE_RAMP_SECONDS = 1.5
CENTER_ALIGNMENT_STABLE_SECONDS = 0.50
CENTER_ALIGNMENT_TIMEOUT_SECONDS = 8.0
CENTER_ALIGNMENT_MAX_ERROR_DEG = 2.0
CENTER_ALIGNMENT_MAX_RATE_DEG_S = 3.0
CIRCLE_BASIC_RMS_PATH_ERROR = 0.060
CIRCLE_BASIC_MAX_PATH_ERROR = 0.120
CIRCLE_BASIC_RMS_RADIAL_ERROR = 0.060
CIRCLE_BASIC_MAX_YAW_ERROR_DEG = 15.0

# Y pass/fail kriteriji: namen je stop-settle-photo, ne laboratorijski ±5 mm.
Y_BASIC_RMS_ERROR = 0.030
Y_BASIC_MAX_ERROR = 0.050
Y_BASIC_RMS_SPEED = 0.030
Y_STRONG_RMS_ERROR = 0.020
Y_STRONG_MAX_ERROR = 0.035
Y_STRONG_RMS_SPEED = 0.020

# Basic/strong kriteriji prvega eksperimentalnega hoverja.
BASIC_RMS_EXZ = 0.030
BASIC_MAX_EXZ = 0.050
BASIC_RMS_VXZ = 0.040
BASIC_MAX_SATURATION_FRACTION = 0.10
STRONG_RMS_EXZ = 0.020
STRONG_MAX_EXZ = 0.035
STRONG_RMS_VXZ = 0.030
STRONG_FINAL_EXZ = 0.020


# ---------------------------------------------------------------------------
# Globalno stanje. NatNet callback teče v knjižnični sprejemni niti.
# ---------------------------------------------------------------------------
args = None
session_started_at = None
flight_started_at = None
flight_ended_at = None
phase = "startup"
flight_result = "NOT_STARTED"
flight_reason = "Program se še ni zagnal."
abort_domain = None
accepting_events = False

current_pose = None
last_valid_pose = None
pose_is_currently_valid = False
pose_sequence = 0
last_packet_time = None
last_valid_time = None
valid_callback_count = 0
invalid_callback_count = 0
rejected_jump_count = 0
frame_callback_count = 0
maximum_valid_gap = 0.0
maximum_control_valid_gap = 0.0
critical_pose_gap_seen = False

ground_position = None
ground_yaw_deg = None
ground_capture_samples = []
air_reference_position = None
air_reference_yaw_deg = None
air_reference_vertical_speed = None
air_reference_horizontal_range = None
air_reference_vertical_range = None
air_reference_yaw_range_deg = None
air_reference_stable_seconds = None

# Takeoff opazovanje med blokirajočim SDK ukazom.
takeoff_command_seconds = None
takeoff_pose_samples = 0
takeoff_invalid_samples = 0
takeoff_max_ground_radius = 0.0
takeoff_max_height = 0.0
takeoff_violation_reason = None

# Aktivna regulacija / tracking.
control_started_at = None          # po zajemu reference; Y/yaw sta lahko aktivna
xz_control_started_at = None       # po grace; od tu naprej štejemo XZ test
xz_control_ended_at = None
control_valid_start = None
control_valid_end = None
control_invalid_start = None
control_invalid_end = None
tracking_pause_count = 0
tracking_paused_seconds = 0.0

# RC / horizontalna statistika.
current_rc = ZERO_RC
last_command_at = None
nonzero_command_count = 0
maximum_horizontal_command = 0
horizontal_saturation_count = 0
horizontal_command_count = 0
horizontal_slew_count = 0
maximum_ground_radius = 0.0
maximum_air_radius = 0.0
maximum_vertical_displacement = 0.0

# Bias estimator (privzeti PD ga nikoli ne posodobi).
bias_x = 0.0
bias_z = 0.0
max_abs_bias_x = 0.0
max_abs_bias_z = 0.0

# Y statistika/stanje.
vertical_nonzero_command_count = 0
vertical_up_saturation_count = 0
vertical_down_saturation_count = 0
maximum_up_command = 0
maximum_down_command = 0
maximum_vertical_error = 0.0
maximum_upward_speed = 0.0
maximum_downward_speed = 0.0
vertical_recovery_count = 0
vertical_upward_recovery_count = 0
vertical_downward_recovery_count = 0
vertical_downward_recovery_completed_count = 0
vertical_downward_recovery_extension_count = 0
maximum_downward_recovery_seconds = 0.0

# Yaw statistika/stanje.
yaw_target_deg = None
yaw_filtered_rate_deg_s = 0.0
yaw_last_error_deg = None
yaw_last_rate_command_deg_s = 0.0
yaw_hold_active = False
yaw_activation_count = 0
yaw_release_count = 0
yaw_nonzero_command_count = 0
yaw_saturation_count = 0
maximum_yaw_command = 0
maximum_yaw_error_deg = 0.0
maximum_yaw_rate_deg_s = 0.0
circle_yaw_target_rate_filtered_deg_s = 0.0

# 2.8.2 capture-orbit state. Center je ena fiksna world X/Z točka.
# Med krogom ne lovimo časovno predpisane faze; napaka položaja je samo radialna.
circle_center_x = None
circle_center_z = None
circle_radius = None
circle_theta0 = None
circle_progress_rad = 0.0
previous_circle_actual_theta = None
circle_started_at = None
circle_completed = False
circle_direction_sign = 1.0
circle_alignment_started_at = None
circle_alignment_stable_at = None
maximum_path_error = 0.0
maximum_radial_error = 0.0

# 2.9.0 capture stanje. Frame-i se med letom samo kopirajo v RAM; disk I/O je po pristanku.
capture_folder = None
capture_enabled = False
capture_stream_started = False
capture_frame_reader = None
capture_buffer = []
capture_metadata_rows = []
capture_missed_events = []
capture_next_slot_index = 0
capture_requested_points = 0
capture_missed_count = 0
capture_write_success_count = 0
capture_write_failure_count = 0
capture_memory_bytes = 0
capture_start_battery = None
capture_disable_reason = None
capture_saved = False

# Landing / rezultati.
landing_acknowledged = None
landing_pose_confirmed = None
landing_attempts = 0
control_rows = []
events = []


# ---------------------------------------------------------------------------
# Osnovna matematika in preverjena mapping/yaw infrastruktura.
# ---------------------------------------------------------------------------
def wrap_radians(angle):
    return math.atan2(math.sin(angle), math.cos(angle))


def wrap_degrees(angle):
    return (angle + 180.0) % 360.0 - 180.0


def heading_vector_xz(yaw_deg):
    """World smer nosu pri obstoječi Motive konvenciji: yaw=0 -> +X, +yaw -> -Z."""
    angle = math.radians(yaw_deg)
    return math.cos(angle), -math.sin(angle)


def yaw_to_world_point_deg(position, center_x, center_z, camera_yaw_offset_deg=0.0):
    """Rigid-body yaw target, da izbrana kamera/nos gleda proti fiksni X/Z točki."""
    dx = center_x - position[0]
    dz = center_z - position[2]
    if math.hypot(dx, dz) < 1.0e-6:
        raise RuntimeError("Yaw target ni definiran: dron je praktično v centru krožnice.")
    point_yaw = math.degrees(math.atan2(-dz, dx))
    return wrap_degrees(point_yaw - camera_yaw_offset_deg)


def clamp(value, limit):
    return max(-limit, min(limit, value))


def rotate_xz(x, z, angle):
    """Ista Y-up yaw konvencija kot v preverjeni 2.6.x preslikavi."""
    cosine = math.cos(angle)
    sine = math.sin(angle)
    return cosine * x + sine * z, -sine * x + cosine * z


def current_mapping(yaw_deg):
    angle = wrap_radians(math.radians(yaw_deg) - CALIBRATION_YAW)
    lr = rotate_xz(LR_COLUMN[0], LR_COLUMN[1], angle)
    fb = rotate_xz(FB_COLUMN[0], FB_COLUMN[1], angle)
    determinant = lr[0] * fb[1] - fb[0] * lr[1]
    if abs(determinant) < MIN_MAPPING_DETERMINANT:
        raise RuntimeError("Horizontalna 2x2 preslikava je singularna oziroma neuporabna.")
    return lr, fb, determinant


def quaternion_yaw_degrees(rotation):
    if len(rotation) != 4 or any(not math.isfinite(float(value)) for value in rotation):
        raise ValueError("Neveljaven quaternion rigid bodyja.")
    x, y, z, w = (float(value) for value in rotation)
    norm = math.sqrt(x*x + y*y + z*z + w*w)
    if norm < 1.0e-9:
        raise ValueError("Quaternion rigid bodyja ima ničelno normo.")
    x, y, z, w = x/norm, y/norm, z/norm, w/norm
    siny_cosp = 2.0 * (w * y + x * z)
    cosy_cosp = 1.0 - 2.0 * (y * y + z * z)
    return math.degrees(math.atan2(siny_cosp, cosy_cosp))


def circular_mean_degrees(values):
    if not values:
        raise ValueError("Za krožno povprečje ni meritev.")
    sin_mean = sum(math.sin(math.radians(value)) for value in values) / len(values)
    cos_mean = sum(math.cos(math.radians(value)) for value in values) / len(values)
    strength = math.hypot(sin_mean, cos_mean)
    return math.degrees(math.atan2(sin_mean, cos_mean)), strength


def update_filtered_yaw_rate(yaw_deg, sample_time, previous_yaw_deg,
                             previous_sample_time, previous_filtered_rate):
    if previous_yaw_deg is None or previous_sample_time is None:
        return 0.0, yaw_deg, sample_time
    elapsed = sample_time - previous_sample_time
    if elapsed <= 0.0:
        return previous_filtered_rate, previous_yaw_deg, previous_sample_time
    if elapsed > MAX_YAW_RATE_SAMPLE_GAP:
        return 0.0, yaw_deg, sample_time
    measured_rate = wrap_degrees(yaw_deg - previous_yaw_deg) / elapsed
    coefficient = 1.0 - math.exp(-elapsed / YAW_RATE_FILTER_TAU)
    filtered_rate = previous_filtered_rate + coefficient * (measured_rate - previous_filtered_rate)
    return filtered_rate, yaw_deg, sample_time


def calculate_yaw_hold_command(target_yaw_deg, yaw_deg, filtered_rate_deg_s, elapsed,
                               target_rate_deg_s=0.0):
    """Yaw PD za statično ali premikajočo center-facing referenco.

    Pri target_rate=0 je zakon identičen staremu yaw hold-u. Med krožnico
    dodamo yaw-rate feed-forward in D na relativni yaw hitrosti, zato za
    sledenje hitrejšemu krogu ni potreben velik stalen kotni zaostanek.
    """
    global yaw_hold_active, yaw_activation_count, yaw_release_count

    yaw_error_deg = wrap_degrees(target_yaw_deg - yaw_deg)
    absolute_error = abs(yaw_error_deg)
    absolute_rate = abs(filtered_rate_deg_s)
    moving_target = abs(target_rate_deg_s) >= 0.5
    if yaw_hold_active:
        if (not moving_target
                and absolute_error <= YAW_HOLD_RELEASE_ERROR_DEG
                and absolute_rate <= YAW_HOLD_RELEASE_RATE_DEG_S):
            yaw_hold_active = False
            yaw_release_count += 1
    elif (
        moving_target
        or absolute_error >= YAW_HOLD_ACTIVATION_ERROR_DEG
        or (absolute_error >= YAW_HOLD_ACTIVATION_MIN_ERROR_DEG
            and absolute_rate >= YAW_HOLD_ACTIVATION_RATE_DEG_S)
    ):
        yaw_hold_active = True
        yaw_activation_count += 1

    if not yaw_hold_active:
        return 0, yaw_error_deg, 0.0, 0.0

    d_term_deg_s = clamp(
        KD_YAW * (target_rate_deg_s - filtered_rate_deg_s),
        MAX_YAW_D_TERM_DEG_S,
    )
    requested_rate_deg_s = clamp(
        target_rate_deg_s + KP_YAW * yaw_error_deg + d_term_deg_s,
        MAX_YAW_RATE_COMMAND_DEG_S,
    )
    raw_yaw_rc = 0.0 if abs(requested_rate_deg_s) < 1.0e-12 else clamp(
        requested_rate_deg_s / FIXED_YAW_GAIN_DEG_PER_S_PER_RC,
        MAX_YAW_RC,
    )
    if 0.0 < abs(raw_yaw_rc) < MIN_EFFECTIVE_YAW_RC:
        raw_yaw_rc = math.copysign(MIN_EFFECTIVE_YAW_RC, raw_yaw_rc)

    previous_yaw_rc = current_rc[3]
    if raw_yaw_rc == 0.0:
        limited_yaw_rc = 0.0
    elif previous_yaw_rc == 0:
        limited_yaw_rc = math.copysign(MIN_EFFECTIVE_YAW_RC, raw_yaw_rc)
    elif previous_yaw_rc * raw_yaw_rc < 0.0:
        limited_yaw_rc = 0.0
    else:
        maximum_change = YAW_RC_SLEW_RATE * max(
            CONTROL_PERIOD,
            min(max(0.0, elapsed), 2.0 * CONTROL_PERIOD),
        )
        limited_yaw_rc = previous_yaw_rc + clamp(raw_yaw_rc - previous_yaw_rc, maximum_change)
        if 0.0 < abs(limited_yaw_rc) < MIN_EFFECTIVE_YAW_RC:
            limited_yaw_rc = math.copysign(MIN_EFFECTIVE_YAW_RC, limited_yaw_rc)

    return int(round(limited_yaw_rc)), yaw_error_deg, requested_rate_deg_s, raw_yaw_rc


# ---------------------------------------------------------------------------
# NatNet callback in pose infrastruktura.
# ---------------------------------------------------------------------------
def receive_new_frame(data):
    global frame_callback_count, last_packet_time
    if accepting_events:
        frame_callback_count += 1
        last_packet_time = time.perf_counter()


def receive_rigid_body_frame(rigid_body_id, position, rotation, is_tracking_valid):
    global current_pose, last_valid_pose, pose_is_currently_valid, pose_sequence
    global last_valid_time, valid_callback_count, invalid_callback_count
    global rejected_jump_count, maximum_valid_gap, maximum_control_valid_gap
    global critical_pose_gap_seen, takeoff_pose_samples, takeoff_invalid_samples
    global takeoff_max_ground_radius, takeoff_max_height, takeoff_violation_reason

    if not accepting_events or args is None or rigid_body_id != args.rigid_body_id:
        return
    now = time.perf_counter()
    if not is_tracking_valid:
        invalid_callback_count += 1
        if phase == "takeoff":
            takeoff_invalid_samples += 1
        pose_is_currently_valid = False
        current_pose = None
        return
    try:
        coordinates = tuple(float(value) for value in position)
        if len(coordinates) != 3 or any(not math.isfinite(value) for value in coordinates):
            raise ValueError
        yaw_deg = quaternion_yaw_degrees(rotation)
    except (TypeError, ValueError, OverflowError):
        invalid_callback_count += 1
        if phase == "takeoff":
            takeoff_invalid_samples += 1
        pose_is_currently_valid = False
        current_pose = None
        return

    if last_valid_pose is not None:
        previous_position, _, previous_time, _ = last_valid_pose
        gap = max(0.0, now - previous_time)
        maximum_valid_gap = max(maximum_valid_gap, gap)
        if phase in ("control_grace", "center_align", "circle"):
            maximum_control_valid_gap = max(maximum_control_valid_gap, gap)
        if phase in ("takeoff", "settling", "control_grace", "center_align", "circle") and gap >= args.pose_timeout:
            critical_pose_gap_seen = True
        if 0.0 < gap <= MAX_POSE_STEP_INTERVAL:
            step_distance = math.dist(coordinates, previous_position)
            if step_distance > MAX_POSE_STEP:
                invalid_callback_count += 1
                rejected_jump_count += 1
                if phase == "takeoff":
                    takeoff_invalid_samples += 1
                pose_is_currently_valid = False
                current_pose = None
                return

    # Callback med blokirajočim takeoff() samo beleži kršitev; ne pošilja SDK ukazov.
    if phase == "takeoff" and ground_position is not None:
        takeoff_pose_samples += 1
        radius = math.hypot(coordinates[0] - ground_position[0], coordinates[2] - ground_position[2])
        height = coordinates[1] - ground_position[1]
        takeoff_max_ground_radius = max(takeoff_max_ground_radius, radius)
        takeoff_max_height = max(takeoff_max_height, height)
        if takeoff_violation_reason is None:
            if radius > args.max_horizontal_distance:
                takeoff_violation_reason = (
                    "Geofence je bil prekoračen med blokirajočim SDK vzletom: "
                    f"{radius:.3f} m > {args.max_horizontal_distance:.3f} m."
                )
            elif height > args.max_height:
                takeoff_violation_reason = (
                    "Višina je bila prekoračena med blokirajočim SDK vzletom: "
                    f"{height:.3f} m > {args.max_height:.3f} m."
                )

    pose_sequence += 1
    sample = (coordinates, yaw_deg, now, pose_sequence)
    last_valid_time = now
    last_valid_pose = sample
    current_pose = sample
    pose_is_currently_valid = True
    valid_callback_count += 1
    if phase == "ground_capture":
        ground_capture_samples.append(sample)


def pose_snapshot(now):
    sample = current_pose if pose_is_currently_valid else None
    age = float("inf") if last_valid_time is None else max(0.0, now - last_valid_time)
    return sample, age


def key_quit_requested():
    if os.name != "nt":
        return False
    try:
        import msvcrt
        if msvcrt.kbhit():
            key = msvcrt.getwch().lower()
            return key == "q"
    except (ImportError, OSError):
        pass
    return False


def wait_for_fresh_pose():
    deadline = time.perf_counter() + args.startup_timeout
    next_message = 0.0
    while time.perf_counter() < deadline:
        now = time.perf_counter()
        snapshot, age = pose_snapshot(now)
        if snapshot is not None and age <= FRESH_CONTROL_POSE_AGE:
            return
        if key_quit_requested():
            raise KeyboardInterrupt
        if now >= next_message:
            print("WAITING | čakam na svežo veljavno OptiTrack pozo ...")
            next_message = now + 0.50
        time.sleep(CONTROL_PERIOD)
    raise RuntimeError("Pred vzletom ni bilo mogoče pridobiti sveže veljavne OptiTrack poze.")


def capture_ground_reference():
    global ground_position, ground_yaw_deg, ground_capture_samples
    deadline = time.perf_counter() + GROUND_CAPTURE_TIMEOUT
    ground_capture_samples = []
    sample_started = None
    observed_invalid_callbacks = invalid_callback_count
    while time.perf_counter() < deadline:
        now = time.perf_counter()
        snapshot, age = pose_snapshot(now)
        if snapshot is None or age > FRESH_CONTROL_POSE_AGE or invalid_callback_count != observed_invalid_callbacks:
            observed_invalid_callbacks = invalid_callback_count
            ground_capture_samples = []
            sample_started = None
            time.sleep(CONTROL_PERIOD)
            continue
        if sample_started is None:
            sample_started = now
        if now - sample_started >= GROUND_CAPTURE_SECONDS:
            break
        if key_quit_requested():
            raise KeyboardInterrupt
        time.sleep(CONTROL_PERIOD)

    samples = [
        (sample[0], sample[1])
        for sample in ground_capture_samples
        if sample_started is not None and sample[2] >= sample_started
    ]
    if sample_started is None or time.perf_counter() - sample_started < GROUND_CAPTURE_SECONDS or len(samples) < 20:
        raise RuntimeError("Pred vzletom ni bilo dovolj veljavnih mirnih OptiTrack vzorcev.")
    position_ranges = [
        max(sample[0][index] for sample in samples) - min(sample[0][index] for sample in samples)
        for index in range(3)
    ]
    if max(position_ranges) > GROUND_MAX_POSITION_RANGE:
        raise RuntimeError(
            f"Dron pred vzletom ni miroval: razpon položaja {max(position_ranges)*1000.0:.1f} mm "
            f"presega {GROUND_MAX_POSITION_RANGE*1000.0:.0f} mm."
        )
    yaw_mean, strength = circular_mean_degrees([sample[1] for sample in samples])
    yaw_deviations = [wrap_degrees(sample[1] - yaw_mean) for sample in samples]
    yaw_range = max(yaw_deviations) - min(yaw_deviations)
    if yaw_range > GROUND_MAX_YAW_RANGE_DEG or strength < 0.98:
        raise RuntimeError(
            f"Yaw pred vzletom ni stabilen: razpon {yaw_range:.2f}° presega {GROUND_MAX_YAW_RANGE_DEG:.1f}°."
        )
    ground_position = tuple(
        sum(sample[0][index] for sample in samples) / len(samples) for index in range(3)
    )
    ground_yaw_deg = yaw_mean
    print(
        f"Izhodišče: ({ground_position[0]:+.3f}, {ground_position[1]:+.3f}, "
        f"{ground_position[2]:+.3f}) m | yaw={ground_yaw_deg:+.2f}° | n={len(samples)} | R={strength:.3f}"
    )


def update_velocity(position, sample_time, previous_position, previous_time, previous_velocity):
    if previous_position is None or previous_time is None:
        return (0.0, 0.0, 0.0), position, sample_time
    elapsed = sample_time - previous_time
    if elapsed <= 0.0:
        return previous_velocity, previous_position, previous_time
    if elapsed > MAX_VELOCITY_SAMPLE_GAP:
        return (0.0, 0.0, 0.0), position, sample_time
    measured = tuple((position[index] - previous_position[index]) / elapsed for index in range(3))
    coefficient_xz = elapsed / (VELOCITY_FILTER_TAU_XZ + elapsed)
    coefficient_y = elapsed / (VELOCITY_FILTER_TAU_Y + elapsed)
    filtered = (
        previous_velocity[0] + coefficient_xz * (measured[0] - previous_velocity[0]),
        previous_velocity[1] + coefficient_y * (measured[1] - previous_velocity[1]),
        previous_velocity[2] + coefficient_xz * (measured[2] - previous_velocity[2]),
    )
    return filtered, position, sample_time


# ---------------------------------------------------------------------------
# ČIST NOV X/Z REGULATOR.
# ---------------------------------------------------------------------------
def reset_horizontal_bias(reason):
    global bias_x, bias_z
    bias_x = 0.0
    bias_z = 0.0
    events.append({"t": time.perf_counter(), "event": "bias_reset", "reason": reason})


def update_bias_estimator(ex, ez, dt):
    """Leaky/bounded bias. Kliče se samo v eksplicitnem načinu PDBIAS."""
    global bias_x, bias_z, max_abs_bias_x, max_abs_bias_z
    step = min(max(0.0, dt), 2.0 * CONTROL_PERIOD)
    bias_x += (args.bias_gamma_x * ex - args.bias_leak * bias_x) * step
    bias_z += (args.bias_gamma_z * ez - args.bias_leak * bias_z) * step
    bias_x = clamp(bias_x, args.max_bias_speed)
    bias_z = clamp(bias_z, args.max_bias_speed)
    max_abs_bias_x = max(max_abs_bias_x, abs(bias_x))
    max_abs_bias_z = max(max_abs_bias_z, abs(bias_z))


def limit_world_speed(ux, uz, max_speed=None):
    limit = args.max_horizontal_speed if max_speed is None else float(max_speed)
    magnitude = math.hypot(ux, uz)
    if magnitude <= limit or magnitude < 1.0e-12:
        return ux, uz, False
    scale = limit / magnitude
    return ux * scale, uz * scale, True


def horizontal_rc_from_velocity(speed_x, speed_z, lr_column, fb_column, determinant):
    return (
        (speed_x * fb_column[1] - fb_column[0] * speed_z) / determinant,
        (lr_column[0] * speed_z - speed_x * lr_column[1]) / determinant,
    )


def calculate_horizontal_hover(position, velocity, yaw_deg, dt, enable_scale=1.0,
                               reference_position=None, reference_velocity_xz=(0.0, 0.0),
                               max_speed=None, max_rc=None, rc_slew=None):
    """XZ PD za hover ALI premikajočo referenco.

    Hover: v_ref=(0,0) -> zakon je identičen 2.7.1.3.
    Trajektorija: doda v_ref feed-forward in D na relativni hitrosti:
        u = v_ref + Kp*(ref-pos) - Kd*(v-v_ref)
    """
    global horizontal_saturation_count, horizontal_command_count, horizontal_slew_count

    ref = air_reference_position if reference_position is None else reference_position
    vx_ref, vz_ref = reference_velocity_xz
    ex = ref[0] - position[0]
    ez = ref[2] - position[2]
    vx, vz = velocity[0], velocity[2]

    p_x = args.kp_x * ex
    d_x = -args.kd_x * (vx - vx_ref)
    p_z = args.kp_z * ez
    d_z = -args.kd_z * (vz - vz_ref)

    if args.controller == "pdbias":
        update_bias_estimator(ex, ez, dt)
    else:
        if abs(bias_x) > 1.0e-12 or abs(bias_z) > 1.0e-12:
            reset_horizontal_bias("controller_without_bias")

    ux_raw = vx_ref + p_x + d_x + bias_x
    uz_raw = vz_ref + p_z + d_z + bias_z
    speed_limit = args.max_horizontal_speed if max_speed is None else float(max_speed)
    rc_limit = args.max_horizontal_rc if max_rc is None else int(max_rc)
    slew_limit = args.horizontal_rc_slew if rc_slew is None else float(rc_slew)
    ux_limited, uz_limited, speed_limited = limit_world_speed(ux_raw, uz_raw, speed_limit)
    ux = ux_limited * enable_scale
    uz = uz_limited * enable_scale

    lr_column, fb_column, determinant = current_mapping(yaw_deg)
    rc_lr_raw, rc_fb_raw = horizontal_rc_from_velocity(
        ux, uz, lr_column, fb_column, determinant
    )

    rc_limited = clamp(rc_lr_raw, rc_limit)
    fb_limited = clamp(rc_fb_raw, rc_limit)
    rc_saturated = (
        speed_limited
        or abs(rc_lr_raw) > rc_limit + 1.0e-9
        or abs(rc_fb_raw) > rc_limit + 1.0e-9
    )
    horizontal_command_count += 1
    if rc_saturated:
        horizontal_saturation_count += 1

    maximum_change = slew_limit * max(
        CONTROL_PERIOD, min(max(0.0, dt), 2.0 * CONTROL_PERIOD)
    )
    lr_slewed = current_rc[0] + clamp(rc_limited - current_rc[0], maximum_change)
    fb_slewed = current_rc[1] + clamp(fb_limited - current_rc[1], maximum_change)
    slew_active = (
        abs(lr_slewed - rc_limited) > 0.51
        or abs(fb_slewed - fb_limited) > 0.51
    )
    if slew_active:
        horizontal_slew_count += 1

    lr = int(round(clamp(lr_slewed, rc_limit)))
    fb = int(round(clamp(fb_slewed, rc_limit)))

    return {
        "x_ref": ref[0], "z_ref": ref[2], "vx_ref": vx_ref, "vz_ref": vz_ref,
        "ex": ex, "ez": ez, "eXZ": math.hypot(ex, ez),
        "vx": vx, "vz": vz, "vXZ": math.hypot(vx, vz),
        "p_x": p_x, "d_x": d_x, "bias_x": bias_x,
        "p_z": p_z, "d_z": d_z, "bias_z": bias_z,
        "ux_raw": ux_raw, "uz_raw": uz_raw,
        "ux": ux, "uz": uz,
        "rc_lr_raw": rc_lr_raw, "rc_fb_raw": rc_fb_raw,
        "rc_lr": lr, "rc_fb": fb,
        "horizontal_saturated": rc_saturated,
        "slew_active": slew_active,
        "enable_scale": enable_scale,
        "speed_limit": speed_limit, "rc_limit": rc_limit, "rc_slew_limit": slew_limit,
    }


# ---------------------------------------------------------------------------
# Y-regulator: donor 2.6.21/2.6.22, brez horizontalnih state odvisnosti.
# ---------------------------------------------------------------------------
def calculate_vertical_command(position, velocity, elapsed, recovery_direction=0):
    """Clean Y PD -> asymmetric empirical RC effort mapping.

    Normal operation:
        effort = KpY * eY - KdY * vY

    No integral, no Y-GUARD, no minimum-effective-UD and no strong-up patch.
    The asymmetric scale is the only actuator nonlinearity intentionally kept:
    +effort uses --rc-per-effort-up, -effort uses --rc-per-effort-down.

    recovery_direction is a safety override only; if it activates, the flight is
    not considered a clean Y-controller pass.
    """
    error_y = air_reference_position[1] - position[1]
    vertical_speed = velocity[1]
    if recovery_direction not in (-1, 0, 1):
        raise RuntimeError("Smer navpičnega emergency brake mora biti -1, 0 ali +1.")

    p_y = args.kp_y * error_y
    d_y = -args.kd_y * vertical_speed

    if recovery_direction > 0:
        effort = MAX_REQUESTED_VERTICAL_UP_SPEED
        scale = args.rc_per_effort_up
        raw_ud_unclamped = float(args.max_ud_up)
        raw_ud = raw_ud_unclamped
    elif recovery_direction < 0:
        effort = -args.max_vertical_down_speed
        scale = args.rc_per_effort_down
        raw_ud_unclamped = -float(args.max_ud_down)
        raw_ud = raw_ud_unclamped
    else:
        effort = p_y + d_y
        effort = max(-args.max_vertical_down_speed, min(MAX_REQUESTED_VERTICAL_UP_SPEED, effort))
        scale = args.rc_per_effort_up if effort >= 0.0 else args.rc_per_effort_down
        raw_ud_unclamped = effort * scale
        raw_ud = max(-args.max_ud_down, min(args.max_ud_up, raw_ud_unclamped))

    vertical_saturated = (
        raw_ud_unclamped > args.max_ud_up + 1.0e-9
        or raw_ud_unclamped < -args.max_ud_down - 1.0e-9
    )
    maximum_change = args.vertical_slew_rate * max(
        CONTROL_PERIOD, min(max(0.0, elapsed), 2.0 * CONTROL_PERIOD)
    )
    limited_ud = current_rc[2] + clamp(raw_ud - current_rc[2], maximum_change)
    vertical_slew_active = abs(limited_ud - raw_ud) > 0.51
    ud = int(round(max(-args.max_ud_down, min(args.max_ud_up, limited_ud))))
    return {
        "rc_ud": ud,
        "error_y": error_y,
        "p_y": p_y,
        "d_y": d_y,
        "effort": effort,
        "scale": scale,
        "rc_ud_raw": raw_ud_unclamped,
        "vertical_saturated": vertical_saturated,
        "vertical_slew_active": vertical_slew_active,
    }


def upward_recovery_decision(elapsed, rise, vertical_speed, starting_speed):
    if rise >= UPWARD_RECOVERY_MAX_RISE or elapsed >= UPWARD_RECOVERY_MAX_SECONDS:
        return "abort"
    if vertical_speed <= UPWARD_RECOVERY_RELEASE_SPEED:
        return "release"
    if elapsed < UPWARD_RECOVERY_SOFT_SECONDS:
        return "hold"
    deceleration = starting_speed - vertical_speed
    if (
        vertical_speed <= UPWARD_RECOVERY_EXTENSION_MAX_SPEED
        and deceleration >= UPWARD_RECOVERY_EXTENSION_MIN_DECELERATION
        and rise <= UPWARD_RECOVERY_EXTENSION_MAX_RISE
    ):
        return "extend"
    return "abort"


# ---------------------------------------------------------------------------
# Reference capture.
# ---------------------------------------------------------------------------
def settling_sample_is_stable(velocity, yaw_rate_deg_s):
    return (
        math.hypot(velocity[0], velocity[2]) <= MAX_SETTLING_HORIZONTAL_SPEED
        and abs(velocity[1]) <= MAX_SETTLING_VERTICAL_SPEED
        and abs(yaw_rate_deg_s) <= MAX_SETTLING_YAW_RATE_DEG_S
    )


def settling_reference_ready(now, settling_started_at, stable_started_at, stable_samples):
    if stable_started_at is None:
        return False, None, None, None, 0.0
    sample_count = max(3, int(math.ceil(MINIMUM_STABLE_SECONDS / CONTROL_PERIOD)) + 1)
    stable_duration = now - stable_started_at
    if (
        now - settling_started_at < args.settle_seconds
        or stable_duration < MINIMUM_STABLE_SECONDS
        or len(stable_samples) < sample_count
    ):
        return False, None, None, None, stable_duration
    recent = stable_samples[-sample_count:]
    xs = [sample[0][0] for sample in recent]
    ys = [sample[0][1] for sample in recent]
    zs = [sample[0][2] for sample in recent]
    horizontal_range = max(max(xs)-min(xs), max(zs)-min(zs))
    vertical_range = max(ys)-min(ys)
    yaw_mean, yaw_strength = circular_mean_degrees([sample[1] for sample in recent])
    yaw_offsets = [wrap_degrees(sample[1]-yaw_mean) for sample in recent]
    yaw_range = max(yaw_offsets)-min(yaw_offsets)
    ready = (
        horizontal_range <= MAX_REFERENCE_HORIZONTAL_RANGE
        and vertical_range <= MAX_REFERENCE_VERTICAL_RANGE
        and yaw_range <= MAX_REFERENCE_YAW_RANGE_DEG
        and yaw_strength >= 0.98
    )
    return ready, horizontal_range, vertical_range, yaw_range, stable_duration


# ---------------------------------------------------------------------------
# RC / safety / logging.
# ---------------------------------------------------------------------------
def send_rc(drone, command, horizontal_limit=None):
    global current_rc, last_command_at, nonzero_command_count
    global maximum_horizontal_command, vertical_nonzero_command_count
    global vertical_up_saturation_count, vertical_down_saturation_count
    global maximum_up_command, maximum_down_command
    global yaw_nonzero_command_count, yaw_saturation_count, maximum_yaw_command

    values = tuple(int(value) for value in command)
    if len(values) != 4:
        raise RuntimeError("RC ukaz mora vsebovati natanko štiri kanale.")
    # Phase-specific horizontalni safety limit. Hover ostane na --max-horizontal-rc,
    # circle runtime pa eksplicitno poda --circle-max-horizontal-rc. Tako send_rc
    # ne zavrne legalnega circle ukaza, hkrati pa hover ne dobi večje avtoritete.
    horizontal_limit = args.max_horizontal_rc if horizontal_limit is None else int(horizontal_limit)
    if max(abs(values[0]), abs(values[1])) > horizontal_limit:
        raise RuntimeError(
            f"RC ukaz presega horizontalno omejitev ({horizontal_limit})."
        )
    if values[2] > args.max_ud_up or values[2] < -args.max_ud_down:
        raise RuntimeError("UD ukaz presega asimetrično navpično omejitev.")
    if abs(values[3]) > MAX_YAW_RC:
        raise RuntimeError("Yaw RC presega preverjeno omejitev.")
    if 0 < abs(values[3]) < MIN_EFFECTIVE_YAW_RC:
        raise RuntimeError("Yaw RC je pod fizično učinkovitim pragom.")
    if any(values):
        snapshot, age = pose_snapshot(time.perf_counter())
        if snapshot is None or age > FRESH_CONTROL_POSE_AGE:
            # 2.8.6: lahko se zgodi race condition: glavna zanka je pravkar dobila
            # veljavno pozo, nato pa callback tik pred send_rc označi en frame kot
            # neveljaven. V tem primeru NE pošljemo novega aktivnega ukaza in tudi
            # ne abortamo celega leta. Naslednji control cikel odloči med kratkim
            # grace oknom in konservativnim RC=0 tracking pause-om.
            return False

    drone.send_rc_control(*values)
    current_rc = values
    last_command_at = time.perf_counter()
    if any(values):
        nonzero_command_count += 1
    maximum_horizontal_command = max(maximum_horizontal_command, abs(values[0]), abs(values[1]))
    if values[2] != 0:
        vertical_nonzero_command_count += 1
        if values[2] > 0:
            maximum_up_command = max(maximum_up_command, values[2])
            if values[2] >= args.max_ud_up:
                vertical_up_saturation_count += 1
        else:
            maximum_down_command = max(maximum_down_command, abs(values[2]))
            if values[2] <= -args.max_ud_down:
                vertical_down_saturation_count += 1
    if values[3] != 0:
        yaw_nonzero_command_count += 1
        maximum_yaw_command = max(maximum_yaw_command, abs(values[3]))
        if abs(values[3]) >= MAX_YAW_RC:
            yaw_saturation_count += 1


def finish_control_tracking():
    global control_valid_end, control_invalid_end
    if control_valid_start is not None and control_valid_end is None:
        control_valid_end = valid_callback_count
    if control_invalid_start is not None and control_invalid_end is None:
        control_invalid_end = invalid_callback_count


def stop_and_abort(drone, reason, domain="safety"):
    global abort_domain
    abort_domain = domain
    finish_control_tracking()
    reset_horizontal_bias("abort")
    try:
        send_rc(drone, ZERO_RC)
    except Exception as error:
        print(f"OPOZORILO: ničelnega RC ukaza ni bilo mogoče poslati: {error}")
    raise RuntimeError(reason)


def print_status(snapshot, age, velocity, xz=None, vertical_error=None,
                 vertical_effort=None, active_elapsed=None):
    if snapshot is None:
        print(
            f"{phase.upper():13s} | LOST | starost zadnje veljavne poze="
            f"{age*1000.0:.1f} ms | RC={current_rc}"
        )
        return
    position, yaw_deg, _, _ = snapshot
    height = position[1] - ground_position[1]
    ground_radius = math.hypot(position[0]-ground_position[0], position[2]-ground_position[2])
    details = ""
    if air_reference_position is not None:
        e_air = math.hypot(position[0]-air_reference_position[0], position[2]-air_reference_position[2])
        details += f" | eXZ={e_air:.3f} m"
    if xz is not None:
        details += (
            f" | e=({xz['ex']:+.3f},{xz['ez']:+.3f}) "
            f"| vXZ={xz['vXZ']:.3f} | P=({xz['p_x']:+.3f},{xz['p_z']:+.3f}) "
            f"| D=({xz['d_x']:+.3f},{xz['d_z']:+.3f}) "
            f"| bias=({xz['bias_x']:+.3f},{xz['bias_z']:+.3f}) "
            f"| world_cmd=({xz['ux']:+.3f},{xz['uz']:+.3f})"
        )
    if vertical_error is not None:
        details += f" | eY={vertical_error:+.3f} m"
    if vertical_effort is not None:
        scale = args.rc_per_effort_up if vertical_effort >= 0.0 else args.rc_per_effort_down
        details += f" | Yeff={vertical_effort:+.3f} | scale={scale:.0f}"
    if active_elapsed is not None:
        details += f" | active={active_elapsed:.1f} s"
    if yaw_last_error_deg is not None:
        details += f" | eYaw={yaw_last_error_deg:+.1f}° | wYaw={yaw_filtered_rate_deg_s:+.1f}°/s"
    print(
        f"{phase.upper():13s} | x={position[0]:+.3f} y={position[1]:+.3f} z={position[2]:+.3f} m "
        f"| h={height:.3f} m | r={ground_radius:.3f} m{details} "
        f"| v=({velocity[0]:+.3f},{velocity[1]:+.3f},{velocity[2]:+.3f}) m/s "
        f"| yaw={yaw_deg:+.1f}° | pose_age={age*1000.0:.1f} ms | RC={current_rc}"
    )


def log_control_cycle(now, dt, snapshot, age, velocity, xz, y_control,
                      vertical_recovery, yaw_error, safety_state="ok"):
    position, yaw_deg, _, _ = snapshot
    control_rows.append({
        "timestamp_perf": now,
        "elapsed": None if xz_control_started_at is None else now - xz_control_started_at,
        "dt": dt,
        "phase": phase,
        "tracking_valid": True,
        "pose_age": age,
        "x": position[0], "y": position[1], "z": position[2], "yaw": yaw_deg,
        "x_ref": xz.get("x_ref", air_reference_position[0]),
        "y_ref": air_reference_position[1],
        "z_ref": xz.get("z_ref", air_reference_position[2]),
        "vx_ref": xz.get("vx_ref", 0.0), "vz_ref": xz.get("vz_ref", 0.0),
        "yaw_ref": yaw_target_deg,
        "center_x": circle_center_x, "center_z": circle_center_z,
        "circle_radius": circle_radius, "circle_progress_deg": math.degrees(circle_progress_rad),
        "radial_error": (None if circle_center_x is None or circle_radius is None else
                         math.hypot(position[0]-circle_center_x, position[2]-circle_center_z)-circle_radius),
        "ex": xz["ex"], "ey": y_control["error_y"], "ez": xz["ez"], "eXZ": xz["eXZ"],
        "vx": velocity[0], "vy": velocity[1], "vz": velocity[2], "vXZ": xz["vXZ"],
        "yaw_rate": yaw_filtered_rate_deg_s,
        "p_x": xz["p_x"], "d_x": xz["d_x"], "bias_x": xz["bias_x"], "ux": xz["ux"],
        "p_z": xz["p_z"], "d_z": xz["d_z"], "bias_z": xz["bias_z"], "uz": xz["uz"],
        "p_y": y_control["p_y"], "d_y": y_control["d_y"],
        "y_effort": y_control["effort"], "y_scale": y_control["scale"],
        "rc_ud_raw": y_control["rc_ud_raw"],
        "rc_lr_raw": xz["rc_lr_raw"], "rc_fb_raw": xz["rc_fb_raw"],
        "rc_lr": current_rc[0], "rc_fb": current_rc[1], "rc_ud": current_rc[2], "rc_yaw": current_rc[3],
        "horizontal_saturated": int(bool(xz["horizontal_saturated"])),
        "slew_active": int(bool(xz["slew_active"])),
        "vertical_saturated": int(bool(y_control["vertical_saturated"])),
        "vertical_slew_active": int(bool(y_control["vertical_slew_active"])),
        "vertical_recovery": int(bool(vertical_recovery)),
        "safety_state": safety_state,
        "enable_scale": xz["enable_scale"],
    })


def read_cached_telemetry(drone):
    getter = getattr(drone, "get_current_state", None)
    if not callable(getter):
        return None
    try:
        state = getter()
    except Exception:
        return None
    if not isinstance(state, dict):
        return None
    return {name: state.get(name) for name in ("h", "tof", "baro", "bat")}


def try_landing(drone):
    global phase, landing_acknowledged, landing_pose_confirmed, landing_attempts
    finish_control_tracking()
    reset_horizontal_bias("landing")
    phase = "landing"
    landing_acknowledged = False
    landing_pose_confirmed = False
    for attempt in range(1, 3):
        landing_attempts = attempt
        try:
            snapshot, age = pose_snapshot(time.perf_counter())
            if snapshot is not None and age < args.pose_timeout:
                height = snapshot[0][1] - ground_position[1]
                if height <= LANDING_CONFIRM_HEIGHT:
                    landing_pose_confirmed = True
                    try:
                        drone.is_flying = False
                    except (AttributeError, TypeError):
                        pass
                    print("OptiTrack potrjuje, da je dron že pristal; dodatni SDK land() ni potreben.")
                    return True
            for _ in range(3):
                send_rc(drone, ZERO_RC)
                time.sleep(CONTROL_PERIOD)
            drone.land()
            landing_acknowledged = True
            deadline = time.perf_counter() + LANDING_CONFIRM_TIMEOUT
            observed_airborne = False
            while time.perf_counter() < deadline:
                snapshot, age = pose_snapshot(time.perf_counter())
                if snapshot is not None and age < args.pose_timeout:
                    height = snapshot[0][1] - ground_position[1]
                    if height <= LANDING_CONFIRM_HEIGHT:
                        landing_pose_confirmed = True
                        print(f"Pristanek potrjen s SDK in OptiTrackom v poskusu {attempt}/2.")
                        return True
                    observed_airborne = True
                time.sleep(CONTROL_PERIOD)
            if not observed_airborne:
                print(f"SDK je potrdil pristanek v poskusu {attempt}/2; OptiTrack ga ni mogel neodvisno potrditi.")
                return True
            print("SDK je odgovoril, vendar OptiTrack še kaže dron v zraku; ponavljam land().")
        except (Exception, KeyboardInterrupt) as error:
            snapshot, age = pose_snapshot(time.perf_counter())
            if snapshot is not None and age < args.pose_timeout:
                height = snapshot[0][1] - ground_position[1]
                if height <= LANDING_CONFIRM_HEIGHT:
                    landing_pose_confirmed = True
                    try:
                        drone.is_flying = False
                    except (AttributeError, TypeError):
                        pass
                    print(
                        f"SDK ni potrdil land() v poskusu {attempt}/2, vendar OptiTrack potrjuje pristanek: "
                        f"višina={height:.3f} m."
                    )
                    return True
            print(f"Poskus pristanka {attempt}/2 ni uspel: {error}; ponovno pošiljam land().")
    return False


# ---------------------------------------------------------------------------
# Flight sequence 2.8.1.1: takeoff -> reference -> center align -> 360° circle -> land.
# ---------------------------------------------------------------------------
# 2.9.0 capture infrastruktura. Flight safety ima vedno prioriteto.
# ---------------------------------------------------------------------------
def create_unique_capture_folder():
    """Ustvari novo per-flight podmapo; obstoječih capture-ov nikoli ne prepiše."""
    os.makedirs(CAPTURE_BASE_DIR, exist_ok=True)
    stamp = datetime.now().strftime("%Y%m%d_%H%M%S")
    base_name = f"capture_{stamp}"
    candidate = os.path.join(CAPTURE_BASE_DIR, base_name)
    suffix = 1
    while os.path.exists(candidate):
        candidate = os.path.join(CAPTURE_BASE_DIR, f"{base_name}_{suffix:02d}")
        suffix += 1
    os.makedirs(candidate, exist_ok=False)
    return candidate


def reset_capture_state():
    global capture_folder, capture_enabled, capture_stream_started, capture_frame_reader
    global capture_buffer, capture_metadata_rows, capture_missed_events
    global capture_next_slot_index, capture_requested_points, capture_missed_count
    global capture_write_success_count, capture_write_failure_count, capture_memory_bytes
    global capture_start_battery, capture_disable_reason, capture_saved

    capture_folder = None
    capture_enabled = False
    capture_stream_started = False
    capture_frame_reader = None
    capture_buffer = []
    capture_metadata_rows = []
    capture_missed_events = []
    capture_next_slot_index = 0
    capture_requested_points = 0
    capture_missed_count = 0
    capture_write_success_count = 0
    capture_write_failure_count = 0
    capture_memory_bytes = 0
    capture_start_battery = None
    capture_disable_reason = None
    capture_saved = False


def initialize_capture_session(drone, battery_percent):
    """Pripravi mapo in Tello video stream. Napaka capture-a ne aborta poleta."""
    global capture_folder, capture_enabled, capture_stream_started, capture_frame_reader
    global capture_start_battery, capture_disable_reason

    reset_capture_state()
    capture_start_battery = int(battery_percent) if battery_percent is not None else None

    try:
        capture_folder = create_unique_capture_folder()
    except Exception as error:
        capture_disable_reason = f"Capture mape ni bilo mogoče ustvariti: {error}"
        print(f"OPOZORILO CAPTURE: {capture_disable_reason}")
        return False

    print("\nCAPTURE SESSION:")
    print(f"Folder: {capture_folder}")
    print(f"Target images: {CAPTURE_TARGET_IMAGES}")
    print(f"Capture spacing: {CAPTURE_STEP_DEG:.1f}° actual progress")
    print(f"Minimum desired: {CAPTURE_MINIMUM_DESIRED}")
    print(f"RAM estimate @ 960x720x3: {CAPTURE_MEMORY_ESTIMATE_BYTES / (1024**2):.0f} MiB")

    if cv2 is None:
        capture_disable_reason = "OpenCV (cv2) ni nameščen; capture je onemogočen."
        print(f"OPOZORILO CAPTURE: {capture_disable_reason}")
        return False

    try:
        drone.streamon()
        capture_stream_started = True
        capture_frame_reader = drone.get_frame_read()
        capture_enabled = True
        try:
            frame = capture_frame_reader.frame
            if frame is not None and hasattr(frame, "shape"):
                print(f"Video stream: aktiven | začetni frame shape={tuple(frame.shape)}")
            else:
                print("Video stream: aktiven | prvi frame še ni pripravljen; capture ga bo preveril med krogom.")
        except Exception:
            print("Video stream: aktiven | prvi frame še ni dostopen; capture ga bo preveril med krogom.")
        return True
    except Exception as error:
        capture_enabled = False
        capture_disable_reason = f"Tello video stream ni bil inicializiran: {error}"
        print(f"OPOZORILO CAPTURE: {capture_disable_reason}")
        return False


def shutdown_capture_stream(drone):
    """Po pristanku ustavi video stream; napaka ne sme blokirati cleanup-a."""
    global capture_stream_started, capture_frame_reader
    if drone is None:
        return
    if capture_stream_started:
        try:
            drone.streamoff()
        except (Exception, KeyboardInterrupt) as error:
            print(f"OPOZORILO CAPTURE: streamoff() ni uspel: {error}")
    if capture_frame_reader is not None:
        stop = getattr(capture_frame_reader, "stop", None)
        if callable(stop):
            try:
                stop()
            except Exception:
                pass
    capture_stream_started = False


def disable_capture(reason):
    """Onemogoči samo image capture; regulator in safety nadaljujeta normalno."""
    global capture_enabled, capture_disable_reason
    capture_enabled = False
    if capture_disable_reason is None:
        capture_disable_reason = str(reason)
    print(f"OPOZORILO CAPTURE: {reason} Capture je onemogočen; flight control ostaja aktiven.")


def capture_due_slots(actual_progress_deg):
    """Vrne nominalne slote, ki so bili od zadnjega cikla prečkani.

    Scheduler ima natanko 150 slotov: 0.0, 2.4, ..., 357.6°. Če se v enem
    control ciklu prečka več slotov, caller shrani samo en frame (za zadnji slot),
    prejšnji pa so eksplicitno missed; istega framea nikoli ne podvajamo.
    """
    global capture_next_slot_index
    progress = max(0.0, float(actual_progress_deg))
    due = []
    epsilon = 1.0e-9
    while capture_next_slot_index < CAPTURE_TARGET_IMAGES:
        scheduled = capture_next_slot_index * CAPTURE_STEP_DEG
        if scheduled > progress + epsilon:
            break
        due.append((capture_next_slot_index, scheduled))
        capture_next_slot_index += 1
    return due


def record_missed_capture(slot_index, scheduled_progress_deg, actual_progress_deg, reason):
    global capture_missed_count
    capture_missed_count += 1
    capture_missed_events.append({
        "slot_index": int(slot_index) + 1,
        "scheduled_progress_deg": float(scheduled_progress_deg),
        "actual_progress_deg": float(actual_progress_deg),
        "wall_clock_timestamp": datetime.now().isoformat(timespec="milliseconds"),
        "reason": str(reason),
    })


def try_capture_frame(now, actual_progress_deg, position, yaw_deg, radial_error,
                      actual_radius, pose_age, due_slots):
    """Največ en frame na control iteration. Noben disk I/O med letom."""
    global capture_requested_points, capture_memory_bytes, capture_enabled

    if not due_slots:
        return

    capture_requested_points += len(due_slots)
    # Če je zaradi hitrega premika prečkanih več thresholdov, preskoči vse razen zadnjega.
    for slot_index, scheduled in due_slots[:-1]:
        record_missed_capture(
            slot_index, scheduled, actual_progress_deg,
            "Več capture thresholdov prečkanih v enem control ciklu; isti frame se ne podvaja."
        )

    slot_index, scheduled_progress = due_slots[-1]
    if not capture_enabled:
        record_missed_capture(slot_index, scheduled_progress, actual_progress_deg,
                              capture_disable_reason or "Capture ni aktiven.")
        return

    try:
        frame = capture_frame_reader.frame if capture_frame_reader is not None else None
        if frame is None:
            record_missed_capture(slot_index, scheduled_progress, actual_progress_deg, "Video frame je None.")
            return
        if not hasattr(frame, "shape") or len(frame.shape) < 2:
            record_missed_capture(slot_index, scheduled_progress, actual_progress_deg, "Video frame nima veljavne shape.")
            return
        if int(getattr(frame, "size", 0)) <= 0 or frame.shape[0] <= 0 or frame.shape[1] <= 0:
            record_missed_capture(slot_index, scheduled_progress, actual_progress_deg, "Video frame je prazen.")
            return

        frame_copy = frame.copy()
        image_index = len(capture_buffer) + 1
        angle_for_name = max(0.0, min(359.9, float(actual_progress_deg)))
        filename = f"img_{image_index:04d}_angle_{angle_for_name:05.1f}.jpg"
        rc_lr, rc_fb, rc_ud, rc_yaw = current_rc
        metadata = {
            "image_index": image_index,
            "filename": filename,
            "capture_slot_index": int(slot_index) + 1,
            "scheduled_progress_deg": float(scheduled_progress),
            "wall_clock_timestamp": datetime.now().isoformat(timespec="milliseconds"),
            "flight_elapsed_s": (now - flight_started_at) if flight_started_at is not None else None,
            "circle_elapsed_s": (now - circle_started_at) if circle_started_at is not None else None,
            "actual_orbit_progress_deg": float(actual_progress_deg),
            "x_m": float(position[0]),
            "y_m": float(position[1]),
            "z_m": float(position[2]),
            "yaw_deg": float(yaw_deg),
            "radial_error_m": float(radial_error),
            "current_radius_m": float(actual_radius),
            "target_radius_m": float(circle_radius),
            "pose_age_ms": float(pose_age * 1000.0),
            "rc_lr": int(rc_lr),
            "rc_fb": int(rc_fb),
            "rc_ud": int(rc_ud),
            "rc_yaw": int(rc_yaw),
            "e_yaw_deg": None if yaw_last_error_deg is None else float(yaw_last_error_deg),
            "battery_start_percent": capture_start_battery,
            "frame_height": int(frame_copy.shape[0]),
            "frame_width": int(frame_copy.shape[1]),
            "frame_channels": int(frame_copy.shape[2]) if len(frame_copy.shape) >= 3 else 1,
            "frame_bytes": int(getattr(frame_copy, "nbytes", 0)),
            "write_success": False,
        }
        capture_buffer.append({"frame": frame_copy, "metadata": metadata})
        capture_metadata_rows.append(metadata)
        capture_memory_bytes += metadata["frame_bytes"]

        if image_index % CAPTURE_PRINT_EVERY == 0 or image_index == CAPTURE_TARGET_IMAGES:
            print(
                f"PHOTO | {image_index:03d}/{CAPTURE_TARGET_IMAGES} | "
                f"progress={actual_progress_deg:.1f}° | RAM={capture_memory_bytes/(1024**2):.0f} MiB"
            )
    except Exception as error:
        # Capture napaka nikoli ne sme preglasiti flight safety logike.
        record_missed_capture(slot_index, scheduled_progress, actual_progress_deg, f"Capture exception: {error}")
        disable_capture(f"Napaka pri kopiranju video framea: {error}")


def capture_summary_dict():
    progress_deg = max(0.0, math.degrees(circle_direction_sign * circle_progress_rad))
    return {
        "base_directory": CAPTURE_BASE_DIR,
        "folder": capture_folder,
        "enabled_at_end": bool(capture_enabled),
        "disable_reason": capture_disable_reason,
        "target_images": CAPTURE_TARGET_IMAGES,
        "minimum_desired": CAPTURE_MINIMUM_DESIRED,
        "capture_step_deg": CAPTURE_STEP_DEG,
        "requested_capture_points": capture_requested_points,
        "buffered_frames": len(capture_metadata_rows),
        "missed_capture_points": capture_missed_count,
        "jpeg_written": capture_write_success_count,
        "jpeg_write_failures": capture_write_failure_count,
        "buffer_memory_bytes": capture_memory_bytes,
        "circle_completed": bool(circle_completed),
        "circle_progress_deg": progress_deg,
        "flight_result": flight_result,
        "abort_reason": None if flight_result == "COMPLETED" else flight_reason,
        "battery_start_percent": capture_start_battery,
    }


def save_capture_session():
    """Po pristanku zapiše JPEG-e, capture_metadata.csv in capture_session.json."""
    global capture_write_success_count, capture_write_failure_count, capture_saved

    if capture_saved:
        return
    capture_saved = True
    if capture_folder is None:
        print("CAPTURE SUMMARY | mapa ni bila ustvarjena; ni podatkov za zapis.")
        return

    # JPEG write je namenoma šele po pristanku.
    for item in capture_buffer:
        metadata = item["metadata"]
        image_path = os.path.join(capture_folder, metadata["filename"])
        try:
            ok = False if cv2 is None else bool(
                cv2.imwrite(image_path, cv2.cvtColor(item["frame"], cv2.COLOR_RGB2BGR), [int(cv2.IMWRITE_JPEG_QUALITY), CAPTURE_FILENAME_QUALITY])
            )
            metadata["write_success"] = ok
            if ok:
                capture_write_success_count += 1
            else:
                capture_write_failure_count += 1
        except Exception as error:
            metadata["write_success"] = False
            metadata["write_error"] = str(error)
            capture_write_failure_count += 1

    metadata_path = os.path.join(capture_folder, "capture_metadata.csv")
    fields = [
        "image_index", "filename", "capture_slot_index", "scheduled_progress_deg",
        "wall_clock_timestamp", "flight_elapsed_s", "circle_elapsed_s",
        "actual_orbit_progress_deg", "x_m", "y_m", "z_m", "yaw_deg",
        "radial_error_m", "current_radius_m", "target_radius_m", "pose_age_ms",
        "rc_lr", "rc_fb", "rc_ud", "rc_yaw", "e_yaw_deg", "battery_start_percent",
        "frame_height", "frame_width", "frame_channels", "frame_bytes",
        "write_success", "write_error",
    ]
    with open(metadata_path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields, extrasaction="ignore")
        writer.writeheader()
        writer.writerows(capture_metadata_rows)

    session_path = os.path.join(capture_folder, "capture_session.json")
    session = capture_summary_dict()
    session["missed_events"] = capture_missed_events
    with open(session_path, "w", encoding="utf-8") as handle:
        json.dump(session, handle, indent=2, ensure_ascii=False)

    print("\nCAPTURE SUMMARY")
    print("-" * 62)
    print(f"Folder: {capture_folder}")
    print(f"Circle completed: {circle_completed}")
    print(f"Progress: {session['circle_progress_deg']:.1f}°")
    print(f"Requested capture points: {capture_requested_points}/{CAPTURE_TARGET_IMAGES}")
    print(f"Frames buffered: {len(capture_metadata_rows)}")
    print(f"JPEG written: {capture_write_success_count}")
    print(f"Missed: {capture_missed_count}")
    print(f"JPEG write failures: {capture_write_failure_count}")
    print(f"Target: {CAPTURE_TARGET_IMAGES}")
    print(f"Minimum: {CAPTURE_MINIMUM_DESIRED}")
    if capture_write_success_count >= CAPTURE_TARGET_IMAGES:
        result_text = "TARGET ACHIEVED"
    elif capture_write_success_count >= CAPTURE_MINIMUM_DESIRED:
        result_text = "CAPTURE COUNT OK"
    else:
        result_text = "WARNING: manj kot 120 slik"
    print(f"Result: {result_text}")
    if capture_disable_reason:
        print(f"Capture warning: {capture_disable_reason}")
    print(f"Metadata: {metadata_path}")
    print(f"Session:  {session_path}")
    print("-" * 62)

    # Sprostitev ~300 MiB raw frame bufferja po uspešnem zapisu.
    for item in capture_buffer:
        item["frame"] = None
    capture_buffer.clear()


# ---------------------------------------------------------------------------
def run_controller(drone):
    global phase, flight_started_at, takeoff_command_seconds
    global takeoff_pose_samples, takeoff_invalid_samples, takeoff_max_ground_radius
    global takeoff_max_height, takeoff_violation_reason, critical_pose_gap_seen
    global air_reference_position, air_reference_yaw_deg, air_reference_vertical_speed
    global air_reference_horizontal_range, air_reference_vertical_range
    global air_reference_yaw_range_deg, air_reference_stable_seconds
    global control_started_at, xz_control_started_at, xz_control_ended_at
    global control_valid_start, control_invalid_start
    global tracking_pause_count, tracking_paused_seconds
    global maximum_ground_radius, maximum_air_radius, maximum_vertical_displacement
    global maximum_vertical_error, maximum_upward_speed, maximum_downward_speed
    global vertical_recovery_count, vertical_upward_recovery_count
    global vertical_downward_recovery_count, vertical_downward_recovery_completed_count
    global vertical_downward_recovery_extension_count, maximum_downward_recovery_seconds
    global yaw_target_deg, yaw_filtered_rate_deg_s, yaw_last_error_deg
    global yaw_last_rate_command_deg_s, maximum_yaw_error_deg, maximum_yaw_rate_deg_s
    global yaw_hold_active, circle_yaw_target_rate_filtered_deg_s
    global circle_center_x, circle_center_z, circle_radius, circle_theta0
    global circle_progress_rad, previous_circle_actual_theta, circle_started_at, circle_completed, circle_direction_sign
    global circle_alignment_started_at, circle_alignment_stable_at
    global maximum_path_error, maximum_radial_error
    global capture_next_slot_index

    phase = "takeoff"
    critical_pose_gap_seen = False
    circle_completed = False
    circle_progress_rad = 0.0
    circle_yaw_target_rate_filtered_deg_s = 0.0
    previous_circle_actual_theta = None
    maximum_path_error = 0.0
    maximum_radial_error = 0.0
    capture_next_slot_index = 0
    takeoff_pose_samples = 0
    takeoff_invalid_samples = 0
    takeoff_max_ground_radius = 0.0
    takeoff_max_height = 0.0
    takeoff_violation_reason = None
    takeoff_started_at = time.perf_counter()
    flight_started_at = takeoff_started_at
    print(
        "Vzlet: SDK takeoff(); nato quality air reference, center alignment in EN kontinuiran 360° krog."
    )
    drone.takeoff()
    takeoff_command_seconds = time.perf_counter() - takeoff_started_at
    if takeoff_violation_reason is not None:
        stop_and_abort(drone, takeoff_violation_reason, domain="startup")
    if critical_pose_gap_seen:
        stop_and_abort(drone, "OptiTrack je med SDK vzletom izgubil pozo predolgo.", domain="tracking")
    if takeoff_command_seconds > args.max_takeoff_block_seconds:
        stop_and_abort(
            drone,
            f"SDK takeoff() je blokiral {takeoff_command_seconds:.2f} s > {args.max_takeoff_block_seconds:.2f} s.",
            domain="startup",
        )

    takeoff_confirmation_started = time.perf_counter()
    takeoff_confirmations = 0
    last_confirmed_sequence = None
    settling_started_at = None
    stable_started_at = None
    stable_samples = []
    previous_position = None
    previous_pose_time = None
    velocity = (0.0, 0.0, 0.0)
    previous_yaw_deg = None
    previous_yaw_sample_time = None
    previous_control_cycle = None
    next_status_at = 0.0
    handled_invalid_callbacks = invalid_callback_count
    pause_started_at = None

    fast_descent_started_at = None
    fast_descent_start_height = None
    upward_disturbance_started_at = None
    upward_recovery_started_at = None
    upward_recovery_start_height = None
    upward_recovery_start_speed = None
    upward_recovery_extended = False

    while True:
        now = time.perf_counter()
        if key_quit_requested():
            raise KeyboardInterrupt
        if now - flight_started_at >= args.max_flight_seconds:
            stop_and_abort(drone, f"Presežen dovoljeni čas leta {args.max_flight_seconds:.1f} s.", domain="safety")

        snapshot, age = pose_snapshot(now)
        if critical_pose_gap_seen or age >= args.pose_timeout:
            stop_and_abort(drone, f"OptiTrack poza izgubljena predolgo; meja={args.pose_timeout:.3f} s.", domain="tracking")

        saw_invalid_frame = invalid_callback_count != handled_invalid_callbacks
        handled_invalid_callbacks = invalid_callback_count

        # 2.8.6: ne reagiramo več na vsak posamezen invalid callback, če je do
        # naslednjega control cikla že na voljo sveža veljavna poza. Če trenutna
        # poza res ni na voljo, dovolimo samo zelo kratko grace okno. V njem NE
        # računamo novega regulatorja in NE pošiljamo novega aktivnega RC ukaza.
        # Če tracking ni obnovljen pravočasno, se izvede stara RC=0 + reset logika.
        tracking_unavailable = snapshot is None or age > FRESH_CONTROL_POSE_AGE
        if tracking_unavailable:
            if (
                phase in ("control_grace", "center_align", "circle")
                and last_valid_pose is not None
                and age <= args.short_tracking_grace
            ):
                if now >= next_status_at:
                    print(
                        f"TRACKING GRACE | brez novega RC; zadnja veljavna poza "
                        f"stara {age*1000.0:.1f} ms."
                    )
                    next_status_at = now + 1.0 / args.print_hz
                time.sleep(min(CONTROL_PERIOD, max(0.001, args.short_tracking_grace-age)))
                continue

            send_rc(drone, ZERO_RC)
            if phase in ("control_grace", "center_align", "circle"):
                if pause_started_at is None:
                    pause_started_at = now
                    tracking_pause_count += 1
                    reset_horizontal_bias("tracking_pause")
                    yaw_hold_active = False
                    events.append({"t": now, "event": "tracking_pause"})
                    print("TRACKING | izguba je presegla grace: RC=0; state se ponovno inicializira.")
            elif phase == "settling":
                stable_started_at = None
                stable_samples.clear()
            if now >= next_status_at:
                print_status(None, age, velocity)
                next_status_at = now + 1.0 / args.print_hz
            time.sleep(min(CONTROL_PERIOD, max(0.001, args.pose_timeout-age)))
            continue

        if phase in ("control_grace", "center_align", "circle") and pause_started_at is not None:
            paused = now - pause_started_at
            tracking_paused_seconds += paused
            if control_started_at is not None:
                control_started_at += paused
            if xz_control_started_at is not None:
                xz_control_started_at += paused
            if circle_started_at is not None:
                circle_started_at += paused
            if circle_alignment_started_at is not None:
                circle_alignment_started_at += paused
            pause_started_at = None
            previous_position = None
            previous_pose_time = None
            previous_control_cycle = now
            velocity = (0.0, 0.0, 0.0)
            previous_yaw_deg = None
            previous_yaw_sample_time = None
            yaw_filtered_rate_deg_s = 0.0
            yaw_hold_active = False
            print(f"TRACKING | sveža poza obnovljena po {paused*1000.0:.1f} ms.")

        position, yaw_deg, sample_time, sequence = snapshot
        velocity, previous_position, previous_pose_time = update_velocity(
            position, sample_time, previous_position, previous_pose_time, velocity
        )
        maximum_upward_speed = max(maximum_upward_speed, velocity[1])
        maximum_downward_speed = max(maximum_downward_speed, -velocity[1])
        ground_radius = math.hypot(position[0]-ground_position[0], position[2]-ground_position[2])
        height = position[1]-ground_position[1]
        maximum_ground_radius = max(maximum_ground_radius, ground_radius)

        if ground_radius > args.max_horizontal_distance:
            stop_and_abort(
                drone,
                f"Presežen absolutni horizontalni geofence: {ground_radius:.3f} m > {args.max_horizontal_distance:.3f} m.",
                domain="xz" if phase in ("center_align", "circle") else "startup",
            )
        if height > args.max_height:
            stop_and_abort(drone, f"Presežena višina: {height:.3f} m > {args.max_height:.3f} m.", domain="y")

        if phase == "takeoff":
            send_rc(drone, ZERO_RC)
            if now - takeoff_confirmation_started >= args.takeoff_timeout:
                stop_and_abort(drone, "Vzlet po takeoff() ni bil pravočasno potrjen z OptiTrackom.", domain="startup")
            if sequence != last_confirmed_sequence:
                last_confirmed_sequence = sequence
                takeoff_confirmations = takeoff_confirmations + 1 if height >= args.min_airborne_height else 0
            if takeoff_confirmations >= TAKEOFF_CONFIRMATION_SAMPLES:
                phase = "settling"
                settling_started_at = now
                previous_yaw_deg = yaw_deg
                previous_yaw_sample_time = sample_time
                print(f"Vzlet potrjen: višina={height:.3f} m, odmik={ground_radius:.3f} m, SDK takeoff={takeoff_command_seconds:.2f} s.")
            if now >= next_status_at:
                print_status(snapshot, age, velocity)
                next_status_at = now + 1.0/args.print_hz
            time.sleep(max(0.001, CONTROL_PERIOD-(time.perf_counter()-now)))
            continue

        if phase == "settling":
            send_rc(drone, ZERO_RC)
            yaw_filtered_rate_deg_s, previous_yaw_deg, previous_yaw_sample_time = update_filtered_yaw_rate(
                yaw_deg, sample_time, previous_yaw_deg, previous_yaw_sample_time, yaw_filtered_rate_deg_s
            )
            if height < args.min_airborne_height:
                stop_and_abort(drone, "Dron je med umirjanjem izgubil varno višino.", domain="startup")
            if now - settling_started_at > args.reference_timeout:
                stop_and_abort(drone, "Po vzletu ni bilo mogoče dobiti kakovostne air reference.", domain="startup")
            if settling_sample_is_stable(velocity, yaw_filtered_rate_deg_s):
                if stable_started_at is None:
                    stable_started_at = now
                    stable_samples.clear()
                stable_samples.append((position, yaw_deg, yaw_filtered_rate_deg_s))
            else:
                stable_started_at = None
                stable_samples.clear()

            ready, h_range, y_range, yaw_range, stable_duration = settling_reference_ready(
                now, settling_started_at, stable_started_at, stable_samples
            )
            if ready:
                sample_count = max(3, int(math.ceil(MINIMUM_STABLE_SECONDS/CONTROL_PERIOD))+1)
                recent = stable_samples[-sample_count:]
                air_reference_position = tuple(
                    sum(sample[0][i] for sample in recent)/len(recent) for i in range(3)
                )
                air_reference_yaw_deg, _ = circular_mean_degrees([sample[1] for sample in recent])
                air_reference_vertical_speed = velocity[1]
                air_reference_horizontal_range = h_range
                air_reference_vertical_range = y_range
                air_reference_yaw_range_deg = yaw_range
                air_reference_stable_seconds = stable_duration

                if args.center_x is None:
                    hx, hz = heading_vector_xz(air_reference_yaw_deg)
                    circle_center_x = air_reference_position[0] + args.circle_radius * hx
                    circle_center_z = air_reference_position[2] + args.circle_radius * hz
                    circle_radius = args.circle_radius
                    center_mode = "AUTO"
                else:
                    circle_center_x = args.center_x
                    circle_center_z = args.center_z
                    circle_radius = math.hypot(
                        air_reference_position[0]-circle_center_x,
                        air_reference_position[2]-circle_center_z,
                    )
                    center_mode = "EXPLICIT"
                    if not args.min_circle_radius <= circle_radius <= args.max_circle_radius:
                        stop_and_abort(
                            drone,
                            f"Eksplicitni center da radij {circle_radius:.3f} m, dovoljen je [{args.min_circle_radius:.2f},{args.max_circle_radius:.2f}] m.",
                            domain="startup",
                        )

                circle_theta0 = math.atan2(
                    air_reference_position[2]-circle_center_z,
                    air_reference_position[0]-circle_center_x,
                )
                circle_direction_sign = -1.0 if args.direction == "cw" else 1.0
                yaw_target_deg = yaw_to_world_point_deg(
                    air_reference_position, circle_center_x, circle_center_z, args.camera_yaw_offset_deg
                )
                yaw_filtered_rate_deg_s = 0.0
                yaw_last_error_deg = wrap_degrees(yaw_target_deg-yaw_deg)
                yaw_last_rate_command_deg_s = 0.0
                previous_yaw_deg = yaw_deg
                previous_yaw_sample_time = sample_time
                reset_horizontal_bias("air_reference")
                control_started_at = now
                control_valid_start = valid_callback_count
                control_invalid_start = invalid_callback_count
                previous_control_cycle = now
                phase = "control_grace"
                print(
                    f"AIR REFERENCE | ({air_reference_position[0]:+.3f},{air_reference_position[1]:+.3f},{air_reference_position[2]:+.3f}) m | yaw={air_reference_yaw_deg:+.2f}°."
                )
                print(
                    f"CIRCLE CENTER {center_mode} | ({circle_center_x:+.3f},{circle_center_z:+.3f}) m | R={circle_radius:.3f} m | začetni yaw target={yaw_target_deg:+.2f}°."
                )
                print(f"CONTROL GRACE | {args.control_enable_grace:.2f} s; XZ=0, Y in center-yaw sta aktivna.")
            if now >= next_status_at:
                print_status(snapshot, age, velocity)
                next_status_at = now + 1.0/args.print_hz
            time.sleep(max(0.001, CONTROL_PERIOD-(time.perf_counter()-now)))
            continue

        yaw_filtered_rate_deg_s, previous_yaw_deg, previous_yaw_sample_time = update_filtered_yaw_rate(
            yaw_deg, sample_time, previous_yaw_deg, previous_yaw_sample_time, yaw_filtered_rate_deg_s
        )
        yaw_target_deg = yaw_to_world_point_deg(
            position, circle_center_x, circle_center_z, args.camera_yaw_offset_deg
        )
        yaw_last_error_deg = wrap_degrees(yaw_target_deg-yaw_deg)
        maximum_yaw_error_deg = max(maximum_yaw_error_deg, abs(yaw_last_error_deg))
        maximum_yaw_rate_deg_s = max(maximum_yaw_rate_deg_s, abs(yaw_filtered_rate_deg_s))

        vertical_displacement = position[1]-air_reference_position[1]
        maximum_vertical_displacement = max(maximum_vertical_displacement, abs(vertical_displacement))
        if phase in ("control_grace", "center_align"):
            start_hold_error = math.hypot(
                position[0]-air_reference_position[0], position[2]-air_reference_position[2]
            )
            if start_hold_error > args.max_air_displacement:
                stop_and_abort(
                    drone,
                    f"Pred začetkom krožnice je XZ odmik od starta {start_hold_error:.3f} m > {args.max_air_displacement:.3f} m.",
                    domain="xz",
                )
        if abs(vertical_displacement) > args.max_air_vertical_displacement:
            stop_and_abort(drone, f"Prevelika sprememba višine: {vertical_displacement:+.3f} m.", domain="y")
        if height < args.min_airborne_height:
            stop_and_abort(drone, f"Dron se je spustil pod varno višino: {height:.3f} m.", domain="y")

        dt = CONTROL_PERIOD if previous_control_cycle is None else max(0.0, now-previous_control_cycle)
        previous_control_cycle = now
        control_elapsed = now-control_started_at

        # Y safety recovery — nespremenjen iz 2.7.1.3.
        vertical_recovery = False
        vertical_recovery_direction = 0
        if velocity[1] <= FAST_DESCENT_SPEED:
            vertical_recovery = True
            vertical_recovery_direction = +1
            upward_disturbance_started_at = None
            upward_recovery_started_at = None
            upward_recovery_start_height = None
            upward_recovery_start_speed = None
            upward_recovery_extended = False
            if fast_descent_started_at is None:
                fast_descent_started_at = now
                fast_descent_start_height = height
                vertical_recovery_count += 1
                vertical_upward_recovery_count += 1
                print(f"Y-RECOVERY | PADANJE | vY={velocity[1]:+.3f} m/s.")
            elif fast_descent_start_height-height >= FAST_DESCENT_MIN_DROP:
                descent_duration = now-fast_descent_started_at
                if descent_duration >= FAST_DESCENT_MAX_RECOVERY_SECONDS or (
                    descent_duration >= FAST_DESCENT_CONFIRM_SECONDS and current_rc[2] >= args.max_ud_up
                ):
                    stop_and_abort(drone, f"Hitro padanje se kljub +UD nadaljuje: vY={velocity[1]:+.3f}.", domain="y")
        else:
            fast_descent_started_at = None
            fast_descent_start_height = None
            if upward_recovery_started_at is not None:
                recovery_elapsed = now-upward_recovery_started_at
                recovery_rise = height-upward_recovery_start_height
                maximum_downward_recovery_seconds = max(maximum_downward_recovery_seconds, recovery_elapsed)
                decision = upward_recovery_decision(recovery_elapsed, recovery_rise, velocity[1], upward_recovery_start_speed)
                if decision == "release":
                    vertical_downward_recovery_completed_count += 1
                    print(f"Y-RECOVERY | vzpenjanje ustavljeno po {recovery_elapsed:.2f} s | dodatni dvig={recovery_rise*1000:+.1f} mm.")
                    upward_disturbance_started_at = None
                    upward_recovery_started_at = None
                    upward_recovery_start_height = None
                    upward_recovery_start_speed = None
                    upward_recovery_extended = False
                elif decision == "abort":
                    stop_and_abort(drone, f"Vzpenjanje se kljub recoveryju nadaljuje: +{recovery_rise:.3f} m.", domain="y")
                else:
                    if decision == "extend" and not upward_recovery_extended:
                        upward_recovery_extended = True
                        vertical_downward_recovery_extension_count += 1
                    vertical_recovery = True
                    vertical_recovery_direction = -1
            else:
                reference_error_y = air_reference_position[1]-position[1]
                safe_descent_clearance = height-args.min_airborne_height >= UPWARD_RECOVERY_MIN_CLEARANCE
                observed = (
                    reference_error_y <= -UPWARD_DISTURBANCE_MIN_ERROR
                    and velocity[1] >= UPWARD_DISTURBANCE_SPEED
                    and safe_descent_clearance
                )
                if observed:
                    if upward_disturbance_started_at is None:
                        upward_disturbance_started_at = now
                    elif now-upward_disturbance_started_at >= UPWARD_DISTURBANCE_CONFIRM_SECONDS:
                        upward_recovery_started_at = now
                        upward_recovery_start_height = height
                        upward_recovery_start_speed = velocity[1]
                        upward_recovery_extended = False
                        upward_disturbance_started_at = None
                        vertical_recovery = True
                        vertical_recovery_direction = -1
                        vertical_recovery_count += 1
                        vertical_downward_recovery_count += 1
                        print(f"Y-RECOVERY | VZPENJANJE | eY={reference_error_y:+.3f} | vY={velocity[1]:+.3f}.")
                else:
                    upward_disturbance_started_at = None

        y_control = calculate_vertical_command(position, velocity, dt, recovery_direction=vertical_recovery_direction)
        vertical_command = y_control["rc_ud"]
        vertical_error = y_control["error_y"]
        vertical_effort = y_control["effort"]
        maximum_vertical_error = max(maximum_vertical_error, abs(vertical_error))

        # 2.8.5: center-facing yaw FF še vedno temelji na DEJANSKI orbitni
        # kotni hitrosti, ker je 2.8.3 s tem zanesljivo dokončal 360°. Ključna
        # sprememba: instantaneous rate pred yaw PD zgladimo z 0.8 s LP filtrom.
        # Tako yaw ne reagira na vsak kratek XZ pospešek ali tracking reset, vendar
        # se počasi prilagodi dejanski povprečni hitrosti orbite.
        yaw_target_rate_deg_s = 0.0
        if phase == "circle" and circle_started_at is not None:
            radial_x_yaw = position[0] - circle_center_x
            radial_z_yaw = position[2] - circle_center_z
            radius_sq_yaw = radial_x_yaw*radial_x_yaw + radial_z_yaw*radial_z_yaw
            raw_yaw_target_rate_deg_s = circle_yaw_target_rate_filtered_deg_s
            if radius_sq_yaw > 0.05*0.05:
                actual_theta_rate_rad_s = (
                    radial_x_yaw*velocity[2] - radial_z_yaw*velocity[0]
                ) / radius_sq_yaw
                raw_yaw_target_rate_deg_s = clamp(
                    -math.degrees(actual_theta_rate_rad_s),
                    MAX_YAW_RATE_COMMAND_DEG_S,
                )
            coefficient_yaw_target = 1.0 - math.exp(
                -max(0.0, dt) / CIRCLE_YAW_TARGET_RATE_FILTER_TAU
            )
            circle_yaw_target_rate_filtered_deg_s += coefficient_yaw_target * (
                raw_yaw_target_rate_deg_s - circle_yaw_target_rate_filtered_deg_s
            )
            yaw_target_rate_deg_s = circle_yaw_target_rate_filtered_deg_s
        else:
            circle_yaw_target_rate_filtered_deg_s = 0.0

        # Med alignmentom dovolimo večjo začetno napako; med samim krogom
        # je max-yaw-target-error safety meja.
        startup_yaw_grace = control_elapsed < YAW_STARTUP_GRACE_SECONDS and abs(yaw_last_error_deg) < YAW_STARTUP_FORCE_ERROR_DEG
        if startup_yaw_grace:
            yaw_hold_active = False
            yaw_command = 0
            yaw_last_rate_command_deg_s = 0.0
        else:
            yaw_command, yaw_last_error_deg, yaw_last_rate_command_deg_s, _ = calculate_yaw_hold_command(
                yaw_target_deg, yaw_deg, yaw_filtered_rate_deg_s, dt,
                target_rate_deg_s=yaw_target_rate_deg_s,
            )
            if control_elapsed < YAW_STARTUP_GRACE_SECONDS:
                yaw_command = int(clamp(yaw_command, YAW_STARTUP_MAX_RC))

        if phase == "control_grace":
            if control_elapsed < args.control_enable_grace:
                dummy_xz = {
                    "x_ref": air_reference_position[0], "z_ref": air_reference_position[2],
                    "vx_ref": 0.0, "vz_ref": 0.0,
                    "ex": air_reference_position[0]-position[0], "ez": air_reference_position[2]-position[2],
                    "eXZ": math.hypot(air_reference_position[0]-position[0], air_reference_position[2]-position[2]),
                    "vx": velocity[0], "vz": velocity[2], "vXZ": math.hypot(velocity[0], velocity[2]),
                    "p_x": 0.0, "d_x": 0.0, "bias_x": bias_x,
                    "p_z": 0.0, "d_z": 0.0, "bias_z": bias_z,
                    "ux_raw": 0.0, "uz_raw": 0.0, "ux": 0.0, "uz": 0.0,
                    "rc_lr_raw": 0.0, "rc_fb_raw": 0.0, "rc_lr": 0, "rc_fb": 0,
                    "horizontal_saturated": False, "slew_active": False, "enable_scale": 0.0,
                }
                send_rc(drone, (0, 0, vertical_command, yaw_command))
                if now >= next_status_at:
                    print_status(snapshot, age, velocity, dummy_xz, vertical_error, vertical_effort)
                    next_status_at = now + 1.0/args.print_hz
                time.sleep(max(0.001, CONTROL_PERIOD-(time.perf_counter()-now)))
                continue
            phase = "center_align"
            circle_alignment_started_at = now
            circle_alignment_stable_at = None
            reset_horizontal_bias("center_align")
            print("CENTER ALIGN | držim začetni XYZ; yaw se poravnava proti fiksnemu centru.")

        if phase == "center_align":
            if now-circle_alignment_started_at > args.center_align_timeout:
                stop_and_abort(drone, "Yaw se ni pravočasno poravnal proti centru.", domain="yaw")
            xz = calculate_horizontal_hover(
                position, velocity, yaw_deg, dt, enable_scale=1.0,
                reference_position=air_reference_position, reference_velocity_xz=(0.0,0.0)
            )
            aligned = abs(yaw_last_error_deg) <= args.center_align_error and abs(yaw_filtered_rate_deg_s) <= args.center_align_rate
            if aligned:
                if circle_alignment_stable_at is None:
                    circle_alignment_stable_at = now
            else:
                circle_alignment_stable_at = None
            send_rc(drone, (xz["rc_lr"], xz["rc_fb"], vertical_command, yaw_command))
            if circle_alignment_stable_at is not None and now-circle_alignment_stable_at >= CENTER_ALIGNMENT_STABLE_SECONDS:
                phase = "circle"
                circle_started_at = now
                xz_control_started_at = now
                circle_progress_rad = 0.0
                circle_yaw_target_rate_filtered_deg_s = 0.0
                capture_next_slot_index = 0
                previous_circle_actual_theta = math.atan2(
                    position[2] - circle_center_z,
                    position[0] - circle_center_x,
                )
                reset_horizontal_bias("circle_start")
                print(
                    f"CIRCLE START | capture-orbit | R={circle_radius:.3f} m | direction={args.direction.upper()} | "
                    f"omega_cmd={args.circle_angular_speed_deg_s:.2f}°/s | ramp={args.circle_ramp_seconds:.1f} s | "
                    f"brez časovnega phase-chasinga | capture={CAPTURE_TARGET_IMAGES} slik @ {CAPTURE_STEP_DEG:.1f}°."
                )
            if now >= next_status_at:
                print_status(snapshot, age, velocity, xz, vertical_error, vertical_effort)
                next_status_at = now + 1.0/args.print_hz
            time.sleep(max(0.001, CONTROL_PERIOD-(time.perf_counter()-now)))
            continue

        # CIRCLE 2.8.5: capture-oriented orbit brez phase-chasinga; XZ je nespremenjen glede na 2.8.2.
        # Referenčna točka je NAJBLIŽJA točka idealne krožnice pri trenutnem
        # dejanskem polarnem kotu drona. Position error je zato radialen,
        # tangencialno gibanje pa določa v_ref. Če dron časovno malo zaostane,
        # ga regulator ne sili agresivno naprej samo zato, da ujame urnik.
        circle_elapsed = now-circle_started_at
        ramp = min(1.0, circle_elapsed/args.circle_ramp_seconds) if args.circle_ramp_seconds > 0 else 1.0
        omega_cmd = math.radians(args.circle_angular_speed_deg_s) * circle_direction_sign * ramp

        radial_x = position[0] - circle_center_x
        radial_z = position[2] - circle_center_z
        actual_radius = math.hypot(radial_x, radial_z)
        if actual_radius < 0.05:
            stop_and_abort(drone, "Dron je preblizu centru za zanesljiv orbit control.", domain="xz")
        theta_actual = math.atan2(radial_z, radial_x)

        # Dejanski, ne časovno ukazan angular progress.
        if previous_circle_actual_theta is None:
            previous_circle_actual_theta = theta_actual
        delta_theta = math.atan2(
            math.sin(theta_actual - previous_circle_actual_theta),
            math.cos(theta_actual - previous_circle_actual_theta),
        )
        previous_circle_actual_theta = theta_actual
        circle_progress_rad += delta_theta

        # Najbližja idealna točka na krožnici -> samo radialna position napaka.
        x_ref = circle_center_x + circle_radius*math.cos(theta_actual)
        z_ref = circle_center_z + circle_radius*math.sin(theta_actual)
        vx_ref = -circle_radius*math.sin(theta_actual)*omega_cmd
        vz_ref = +circle_radius*math.cos(theta_actual)*omega_cmd
        moving_ref = (x_ref, air_reference_position[1], z_ref)

        radial_error = actual_radius-circle_radius
        path_error = math.hypot(position[0]-x_ref, position[2]-z_ref)
        maximum_path_error = max(maximum_path_error, path_error)
        maximum_radial_error = max(maximum_radial_error, abs(radial_error))
        maximum_air_radius = max(maximum_air_radius, path_error)
        # V capture načinu je phase error namerno nepomemben. Safety gleda radialni
        # odmik od objekta/centra, geofence, Y in yaw. path_error je tukaj
        # praktično |radial_error| in ostane v logu zaradi kompatibilnosti.
        if path_error > args.max_path_error:
            stop_and_abort(drone, f"Prevelik orbit/radialni odmik: {path_error:.3f} m.", domain="xz")
        if abs(radial_error) > args.max_radial_error:
            stop_and_abort(drone, f"Prevelika radialna napaka krožnice: {radial_error:+.3f} m.", domain="xz")
        if abs(yaw_last_error_deg) > args.max_yaw_target_error:
            stop_and_abort(drone, f"Yaw ne sledi centru: eYaw={yaw_last_error_deg:+.1f}°.", domain="yaw")

        xz = calculate_horizontal_hover(
            position, velocity, yaw_deg, dt, enable_scale=1.0,
            reference_position=moving_ref, reference_velocity_xz=(vx_ref, vz_ref),
            max_speed=args.circle_max_horizontal_speed,
            max_rc=args.circle_max_horizontal_rc,
            rc_slew=args.circle_horizontal_rc_slew,
        )
        command = (xz["rc_lr"], xz["rc_fb"], vertical_command, yaw_command)
        send_rc(drone, command, horizontal_limit=args.circle_max_horizontal_rc)
        log_control_cycle(now, dt, snapshot, age, velocity, xz, y_control, vertical_recovery, yaw_last_error_deg)

        signed_actual_progress = circle_direction_sign * circle_progress_rad
        actual_progress_deg = max(0.0, math.degrees(signed_actual_progress))
        due_slots = capture_due_slots(actual_progress_deg)
        if due_slots:
            try_capture_frame(
                now, actual_progress_deg, position, yaw_deg, radial_error,
                actual_radius, age, due_slots,
            )

        if now >= next_status_at:
            print_status(snapshot, age, velocity, xz, vertical_error, vertical_effort, active_elapsed=circle_elapsed)
            print(
                f"  CIRCLE | actual_progress={max(0.0, math.degrees(signed_actual_progress)):.1f}/360° | "
                f"center=({circle_center_x:+.3f},{circle_center_z:+.3f}) | "
                f"radial_err={radial_error*1000:+.0f} mm | orbit_err={path_error*1000:.0f} mm | "
                f"yaw_target={yaw_target_deg:+.1f}°."
            )
            next_status_at = now + 1.0/args.print_hz

        if signed_actual_progress >= 2.0*math.pi-1.0e-9:
            circle_completed = True
            xz_control_ended_at = now
            finish_control_tracking()
            send_rc(drone, ZERO_RC)
            print(f"CIRCLE COMPLETE | dejanskih 360° v {circle_elapsed:.2f} s; sledi pristanek.")
            return

        time.sleep(max(0.001, CONTROL_PERIOD-(time.perf_counter()-now)))


# ---------------------------------------------------------------------------
# Rezultati.
# ---------------------------------------------------------------------------
def rms(values):
    return None if not values else math.sqrt(sum(value*value for value in values)/len(values))


def mean(values):
    return None if not values else sum(values)/len(values)


def linear_slope(rows, key):
    if len(rows) < 2:
        return 0.0
    ts = [row["elapsed"] for row in rows]
    ys = [row[key] for row in rows]
    tbar, ybar = mean(ts), mean(ys)
    denom = sum((t-tbar)**2 for t in ts)
    if denom < 1e-12:
        return 0.0
    return sum((t-tbar)*(y-ybar) for t,y in zip(ts,ys))/denom


def build_summary(cached_telemetry):
    active_rows = [row for row in control_rows if row["phase"] == "circle" and row["elapsed"] is not None]
    active_duration = 0.0
    if active_rows:
        active_duration = max(row["elapsed"] for row in active_rows) - min(row["elapsed"] for row in active_rows)
    if xz_control_started_at is not None and xz_control_ended_at is not None:
        active_duration = max(active_duration, xz_control_ended_at-xz_control_started_at)

    if active_rows:
        end_elapsed = max(row["elapsed"] for row in active_rows)
        last_rows = [row for row in active_rows if row["elapsed"] >= end_elapsed-SUMMARY_WINDOW_SECONDS]
    else:
        last_rows = []

    def metric_rows(rows):
        if not rows:
            return {}
        exs = [row["ex"] for row in rows]
        ezs = [row["ez"] for row in rows]
        exz = [row["eXZ"] for row in rows]
        vxz = [row["vXZ"] for row in rows]
        return {
            "initial_eXZ_m": rows[0]["eXZ"],
            "max_eXZ_m": max(exz),
            "mean_eXZ_m": mean(exz),
            "rms_eXZ_m": rms(exz),
            "final_eXZ_m": rows[-1]["eXZ"],
            "rms_eX_m": rms(exs),
            "rms_eZ_m": rms(ezs),
            "max_abs_eX_m": max(abs(v) for v in exs),
            "max_abs_eZ_m": max(abs(v) for v in ezs),
            "max_vXZ_mps": max(vxz),
            "mean_vXZ_mps": mean(vxz),
            "rms_vXZ_mps": rms(vxz),
            "final_vXZ_mps": rows[-1]["vXZ"],
        }

    all_metrics = metric_rows(active_rows)
    window_metrics = metric_rows(last_rows)

    def y_metric_rows(rows):
        if not rows:
            return {}
        eys = [row["ey"] for row in rows]
        vys = [row["vy"] for row in rows]
        return {
            "rms_eY_m": rms(eys),
            "max_abs_eY_m": max(abs(v) for v in eys),
            "mean_eY_m": mean(eys),
            "final_eY_m": eys[-1],
            "rms_vY_mps": rms(vys),
            "max_abs_vY_mps": max(abs(v) for v in vys),
            "final_vY_mps": vys[-1],
        }

    y_all_metrics = y_metric_rows(active_rows)
    y_window_metrics = y_metric_rows(last_rows)

    def y_behavior_metrics(rows):
        if not rows:
            return {}
        duration = sum(max(0.0, row.get("dt", 0.0) or 0.0) for row in rows)
        if duration <= 1.0e-9:
            duration = len(rows) * CONTROL_PERIOD

        def time_fraction(limit):
            inside = sum(
                max(0.0, row.get("dt", 0.0) or CONTROL_PERIOD)
                for row in rows if abs(row["ey"]) <= limit
            )
            return min(1.0, inside / duration) if duration > 0.0 else 0.0

        uds = [row["rc_ud"] for row in rows]
        zero_crossings = 0
        crossing_times = []
        previous_sign = 0
        for row in rows:
            ey = row["ey"]
            sign = 1 if ey > 0.002 else (-1 if ey < -0.002 else 0)
            if sign and previous_sign and sign != previous_sign:
                zero_crossings += 1
                crossing_times.append(row["elapsed"])
            if sign:
                previous_sign = sign
        periods = [crossing_times[i] - crossing_times[i-2] for i in range(2, len(crossing_times))]
        estimated_period = mean(periods) if periods else None
        return {
            "time_fraction_within_10mm": time_fraction(0.010),
            "time_fraction_within_20mm": time_fraction(0.020),
            "time_fraction_within_30mm": time_fraction(0.030),
            "ud_rms_rc": rms(uds),
            "ud_zero_fraction": sum(int(value == 0) for value in uds) / len(uds),
            "ud_positive_fraction": sum(int(value > 0) for value in uds) / len(uds),
            "ud_negative_fraction": sum(int(value < 0) for value in uds) / len(uds),
            "zero_crossings_2mm_hysteresis": zero_crossings,
            "estimated_oscillation_period_s": estimated_period,
            "vertical_slew_fraction": sum(int(row.get("vertical_slew_active", 0)) for row in rows) / len(rows),
        }

    y_all_behavior_metrics = y_behavior_metrics(active_rows)
    y_window_behavior_metrics = y_behavior_metrics(last_rows)
    y_ud_saturation_fraction = (
        sum(int(row.get("vertical_saturated", 0)) for row in active_rows) / len(active_rows)
        if active_rows else 0.0
    )
    saturation_fraction = (
        sum(int(row["horizontal_saturated"]) for row in active_rows)/len(active_rows)
        if active_rows else 0.0
    )
    divergence_slope = linear_slope(last_rows, "eXZ") if last_rows else 0.0
    sustained_divergence = False
    if len(last_rows) >= 2:
        sustained_divergence = (
            last_rows[-1]["eXZ"] > last_rows[0]["eXZ"] + 0.030
            and divergence_slope > 0.005
        )
    control_valid = 0 if control_valid_start is None else max(0, (control_valid_end or valid_callback_count)-control_valid_start)
    control_invalid = 0 if control_invalid_start is None else max(0, (control_invalid_end or invalid_callback_count)-control_invalid_start)
    tracking_healthy = (
        control_invalid <= 5
        and tracking_paused_seconds <= 0.20
        and maximum_control_valid_gap < args.pose_timeout
        and not critical_pose_gap_seen
    )

    radial_errors = [abs(row.get("radial_error") or 0.0) for row in active_rows]
    yaw_errors = [abs(wrap_degrees((row.get("yaw_ref") or 0.0) - row.get("yaw", 0.0))) for row in active_rows]
    circle_metrics = {
        "completed": bool(circle_completed),
        "progress_deg": abs(math.degrees(circle_progress_rad)),
        "center_x": circle_center_x, "center_z": circle_center_z, "radius_m": circle_radius,
        "rms_path_error_m": (rms([row["eXZ"] for row in active_rows]) if active_rows else None),
        "max_path_error_m": (max([row["eXZ"] for row in active_rows]) if active_rows else None),
        "rms_radial_error_m": (rms(radial_errors) if radial_errors else None),
        "max_radial_error_m": (max(radial_errors) if radial_errors else None),
        "rms_yaw_error_deg": (rms(yaw_errors) if yaw_errors else None),
        "max_yaw_error_deg": (max(yaw_errors) if yaw_errors else None),
    }

    y_basic_pass = False
    y_strong_pass = False
    circle_basic_pass = False
    if active_duration >= MIN_VALID_XZ_TEST_SECONDS and window_metrics and y_window_metrics and active_rows:
        y_basic_pass = (
            y_window_metrics["rms_eY_m"] <= Y_BASIC_RMS_ERROR
            and y_window_metrics["max_abs_eY_m"] <= Y_BASIC_MAX_ERROR
            and y_window_metrics["rms_vY_mps"] <= Y_BASIC_RMS_SPEED
            and y_ud_saturation_fraction <= 0.10
            and vertical_recovery_count == 0
            and tracking_healthy
        )
        y_strong_pass = (
            y_basic_pass
            and y_window_metrics["rms_eY_m"] <= Y_STRONG_RMS_ERROR
            and y_window_metrics["max_abs_eY_m"] <= Y_STRONG_MAX_ERROR
            and y_window_metrics["rms_vY_mps"] <= Y_STRONG_RMS_SPEED
            and abs(y_window_metrics["final_eY_m"]) <= 0.020
        )
        circle_basic_pass = (
            circle_completed
            and circle_metrics["rms_path_error_m"] is not None
            and circle_metrics["rms_path_error_m"] <= CIRCLE_BASIC_RMS_PATH_ERROR
            and circle_metrics["max_path_error_m"] <= CIRCLE_BASIC_MAX_PATH_ERROR
            and circle_metrics["rms_radial_error_m"] <= CIRCLE_BASIC_RMS_RADIAL_ERROR
            and circle_metrics["max_yaw_error_deg"] <= CIRCLE_BASIC_MAX_YAW_ERROR_DEG
            and y_basic_pass
            and tracking_healthy
        )

    if xz_control_started_at is None or active_duration < MIN_VALID_XZ_TEST_SECONDS:
        test_result = "INVALID_SAFETY_ABORT" if flight_result in ("SAFETY_ABORT", "LANDING_FAILED") else "INVALID"
    elif flight_result == "SAFETY_ABORT":
        test_result = "SAFETY_ABORT"
    elif circle_basic_pass and y_strong_pass:
        test_result = "STRONG_PASS"
    elif circle_basic_pass:
        test_result = "BASIC_PASS"
    elif circle_completed:
        test_result = "CIRCLE_COMPLETE_NEEDS_TUNING"
    else:
        test_result = "CONTROL_FAIL"

    result = "PASS" if test_result in ("BASIC_PASS", "STRONG_PASS") else "FAIL"
    return {
        "program_version": PROGRAM_VERSION,
        "result": result,
        "y_test_result": test_result,
        "flight_result": flight_result,
        "flight_reason": flight_reason,
        "abort_domain": abort_domain,
        "controller": "circle_tracking_center_yaw",
        "circle": circle_metrics,
        "gains": {"kp_x": args.kp_x, "kd_x": args.kd_x, "kp_z": args.kp_z, "kd_z": args.kd_z},
        "y_controller": {
            "kp_y": args.kp_y, "kd_y": args.kd_y,
            "rc_per_effort_up": args.rc_per_effort_up,
            "rc_per_effort_down": args.rc_per_effort_down,
            "max_ud_up": args.max_ud_up, "max_ud_down": args.max_ud_down,
            "slew_rc_per_s": args.vertical_slew_rate,
            "integral": False, "direction_guard": False, "hard_min_ud": False,
        },
        "y_all_active_metrics": y_all_metrics,
        "y_last_5s_metrics": y_window_metrics,
        "y_all_behavior_metrics": y_all_behavior_metrics,
        "y_last_5s_behavior_metrics": y_window_behavior_metrics,
        "y_ud_saturation_fraction": y_ud_saturation_fraction,
        "vertical_nonzero_command_count": vertical_nonzero_command_count,
        "bias": {
            "gamma_x": args.bias_gamma_x, "gamma_z": args.bias_gamma_z,
            "leak": args.bias_leak, "max_speed_mps": args.max_bias_speed,
            "max_abs_bx_mps": max_abs_bias_x, "max_abs_bz_mps": max_abs_bias_z,
            "final_bx_mps": bias_x, "final_bz_mps": bias_z,
        },
        "limits": {
            "max_horizontal_speed_mps": args.max_horizontal_speed,
            "max_horizontal_rc": args.max_horizontal_rc,
            "horizontal_rc_slew": args.horizontal_rc_slew,
            "circle_max_horizontal_speed_mps": args.circle_max_horizontal_speed,
            "circle_max_horizontal_rc": args.circle_max_horizontal_rc,
            "circle_horizontal_rc_slew": args.circle_horizontal_rc_slew,
            "max_air_displacement_m": args.max_air_displacement,
        },
        "reference": {
            "ground_position": ground_position,
            "ground_yaw_deg": ground_yaw_deg,
            "air_position": air_reference_position,
            "air_yaw_deg": air_reference_yaw_deg,
            "air_vertical_speed_mps": air_reference_vertical_speed,
            "horizontal_range_m": air_reference_horizontal_range,
            "vertical_range_m": air_reference_vertical_range,
            "yaw_range_deg": air_reference_yaw_range_deg,
            "stable_seconds": air_reference_stable_seconds,
        },
        "active_duration_s": active_duration,
        "all_active_metrics": all_metrics,
        "last_5s_metrics": window_metrics,
        "sustained_divergence": sustained_divergence,
        "last_5s_eXZ_slope_mps": divergence_slope,
        "horizontal_saturation_count": horizontal_saturation_count,
        "horizontal_command_count": horizontal_command_count,
        "horizontal_saturation_fraction": saturation_fraction,
        "horizontal_slew_count": horizontal_slew_count,
        "maximum_horizontal_rc": maximum_horizontal_command,
        "y_behavior": {
            "max_abs_error_m": maximum_vertical_error,
            "max_upward_speed_mps": maximum_upward_speed,
            "max_downward_speed_mps": maximum_downward_speed,
            "max_up_rc": maximum_up_command,
            "max_down_rc": maximum_down_command,
            "recovery_count": vertical_recovery_count,
        },
        "yaw_behavior": {
            "max_abs_error_deg": maximum_yaw_error_deg,
            "max_abs_rate_deg_s": maximum_yaw_rate_deg_s,
            "active_commands": yaw_nonzero_command_count,
            "max_rc": maximum_yaw_command,
        },
        "tracking": {
            "valid_total": valid_callback_count,
            "invalid_total": invalid_callback_count,
            "valid_control": control_valid,
            "invalid_control": control_invalid,
            "pause_count": tracking_pause_count,
            "paused_seconds": tracking_paused_seconds,
            "max_valid_gap_s": maximum_valid_gap,
            "max_control_gap_s": maximum_control_valid_gap,
            "healthy": tracking_healthy,
        },
        "takeoff": {
            "sdk_seconds": takeoff_command_seconds,
            "pose_samples": takeoff_pose_samples,
            "invalid_samples": takeoff_invalid_samples,
            "max_ground_radius_m": takeoff_max_ground_radius,
            "max_height_m": takeoff_max_height,
        },
        "landing": {
            "acknowledged": landing_acknowledged,
            "pose_confirmed": landing_pose_confirmed,
            "attempts": landing_attempts,
        },
        "telemetry": cached_telemetry,
        "capture": capture_summary_dict(),
        "row_count": len(control_rows),
    }


def save_results(summary):
    os.makedirs(args.output_dir, exist_ok=True)
    timestamp = datetime.now().strftime("%Y%m%d_%H%M%S_%f")
    label = "".join(ch if ch.isalnum() or ch in "-_" else "_" for ch in args.label.strip())
    stem = f"regulator_290_capture_150_images_{timestamp}"
    if label:
        stem += f"_{label}"
    csv_path = os.path.join(args.output_dir, stem + ".csv")
    json_path = os.path.join(args.output_dir, stem + "_summary.json")

    fields = [
        "timestamp_perf","elapsed","dt","phase","tracking_valid","pose_age",
        "x","y","z","yaw","x_ref","y_ref","z_ref","vx_ref","vz_ref","yaw_ref",
        "center_x","center_z","circle_radius","circle_progress_deg","radial_error",
        "ex","ey","ez","eXZ","vx","vy","vz","vXZ","yaw_rate",
        "p_x","d_x","bias_x","ux","p_z","d_z","bias_z","uz",
        "p_y","d_y","y_effort","y_scale","rc_ud_raw",
        "rc_lr_raw","rc_fb_raw","rc_lr","rc_fb","rc_ud","rc_yaw",
        "horizontal_saturated","slew_active","vertical_saturated","vertical_slew_active",
        "vertical_recovery","safety_state","enable_scale",
    ]
    with open(csv_path, "w", newline="", encoding="utf-8") as handle:
        writer = csv.DictWriter(handle, fieldnames=fields)
        writer.writeheader()
        writer.writerows(control_rows)
    with open(json_path, "w", encoding="utf-8") as handle:
        json.dump(summary, handle, indent=2, ensure_ascii=False)
    return csv_path, json_path


def fmt_mm(value):
    return "N/A" if value is None else f"{value*1000.0:.1f} mm"


def fmt_mps(value):
    return "N/A" if value is None else f"{value:.3f} m/s"


def print_summary(summary, csv_path, json_path):
    allm = summary["all_active_metrics"]
    last = summary["last_5s_metrics"]
    print("\n" + "="*78)
    print(
        f"REGULATOR 2.9.0 CAPTURE 150 + SHORT TRACKING GRACE: {summary['y_test_result']} | "
        f"flight={summary['flight_result']} | controller={summary['controller'].upper()}"
    )
    print(f"Razlog: {summary['flight_reason']}")
    print(f"Aktivni XZ čas: {summary['active_duration_s']:.2f} s | vzorci={summary['row_count']}")
    cm = summary.get("circle", {})
    if cm:
        print(
            f"CIRCLE | completed={cm.get('completed')} | progress={cm.get('progress_deg',0.0):.1f}° | "
            f"R={cm.get('radius_m') if cm.get('radius_m') is not None else float('nan'):.3f} m | "
            f"RMS/max path={fmt_mm(cm.get('rms_path_error_m'))}/{fmt_mm(cm.get('max_path_error_m'))} | "
            f"RMS/max radial={fmt_mm(cm.get('rms_radial_error_m'))}/{fmt_mm(cm.get('max_radial_error_m'))} | "
            f"RMS/max yaw={cm.get('rms_yaw_error_deg') if cm.get('rms_yaw_error_deg') is not None else float('nan'):.1f}/"
            f"{cm.get('max_yaw_error_deg') if cm.get('max_yaw_error_deg') is not None else float('nan'):.1f}°"
        )
    if allm:
        print(
            "Celoten test | "
            f"RMS eXZ={fmt_mm(allm['rms_eXZ_m'])} | max={fmt_mm(allm['max_eXZ_m'])} | "
            f"final={fmt_mm(allm['final_eXZ_m'])} | RMS vXZ={fmt_mps(allm['rms_vXZ_mps'])}"
        )
        print(
            f"Po oseh | RMS eX={fmt_mm(allm['rms_eX_m'])} | RMS eZ={fmt_mm(allm['rms_eZ_m'])} | "
            f"max|eX|={fmt_mm(allm['max_abs_eX_m'])} | max|eZ|={fmt_mm(allm['max_abs_eZ_m'])}"
        )
    if last:
        print(
            "Zadnjih 5 s | "
            f"RMS eXZ={fmt_mm(last['rms_eXZ_m'])} | max={fmt_mm(last['max_eXZ_m'])} | "
            f"final={fmt_mm(last['final_eXZ_m'])} | RMS vXZ={fmt_mps(last['rms_vXZ_mps'])}"
        )
    print(
        f"XZ control | max RC={summary['maximum_horizontal_rc']} / circle {summary['limits']['circle_max_horizontal_rc']} | "
        f"saturacije={summary['horizontal_saturation_count']} "
        f"({100.0*summary['horizontal_saturation_fraction']:.1f}%) | slew={summary['horizontal_slew_count']} | "
        f"divergenca={'DA' if summary['sustained_divergence'] else 'NE'}"
    )
    b = summary["bias"]
    print(
        f"Bias | max bx={b['max_abs_bx_mps']:.4f} m/s | max bz={b['max_abs_bz_mps']:.4f} m/s | "
        f"final=({b['final_bx_mps']:+.4f},{b['final_bz_mps']:+.4f}) m/s"
    )
    ya = summary.get("y_all_active_metrics", {})
    yl = summary.get("y_last_5s_metrics", {})
    if ya:
        print(
            f"Y celoten | RMS eY={fmt_mm(ya['rms_eY_m'])} | max={fmt_mm(ya['max_abs_eY_m'])} | "
            f"final={fmt_mm(ya['final_eY_m'])} | RMS vY={fmt_mps(ya['rms_vY_mps'])}"
        )
    if yl:
        print(
            f"Y zadnjih 5 s | RMS eY={fmt_mm(yl['rms_eY_m'])} | max={fmt_mm(yl['max_abs_eY_m'])} | "
            f"final={fmt_mm(yl['final_eY_m'])} | RMS vY={fmt_mps(yl['rms_vY_mps'])}"
        )
    ybm = summary.get("y_last_5s_behavior_metrics", {})
    if ybm:
        period = ybm.get("estimated_oscillation_period_s")
        period_text = "N/A" if period is None else f"{period:.2f} s"
        print(
            "Y zadnjih 5 s dodatno | "
            f"čas ±10/20/30 mm={100*ybm['time_fraction_within_10mm']:.0f}/"
            f"{100*ybm['time_fraction_within_20mm']:.0f}/"
            f"{100*ybm['time_fraction_within_30mm']:.0f}% | "
            f"UD RMS={ybm['ud_rms_rc']:.1f} | UD=0 {100*ybm['ud_zero_fraction']:.0f}% | "
            f"crossings={ybm['zero_crossings_2mm_hysteresis']} | period≈{period_text}"
        )
    yc = summary["y_controller"]
    print(
        f"Y controller | Kp={yc['kp_y']:.2f} Kd={yc['kd_y']:.2f} | scale up/down="
        f"{yc['rc_per_effort_up']:.0f}/{yc['rc_per_effort_down']:.0f} | "
        f"UD saturation={100.0*summary['y_ud_saturation_fraction']:.1f}%"
    )
    y = summary["y_behavior"]
    print(
        f"Y BEHAVIOR | max |eY|={y['max_abs_error_m']*1000.0:.1f} mm | "
        f"vY up/down=+{y['max_upward_speed_mps']:.3f}/-{y['max_downward_speed_mps']:.3f} m/s | "
        f"UD max=+{y['max_up_rc']}/-{y['max_down_rc']} | recovery={y['recovery_count']}"
    )
    yw = summary["yaw_behavior"]
    print(
        f"YAW | max |e|={yw['max_abs_error_deg']:.1f}° | max |rate|={yw['max_abs_rate_deg_s']:.1f}°/s | "
        f"active RC={yw['active_commands']} | max RC={yw['max_rc']}"
    )
    tr = summary["tracking"]
    print(
        f"Tracking | control valid/invalid={tr['valid_control']}/{tr['invalid_control']} | "
        f"max gap={tr['max_control_gap_s']*1000.0:.1f} ms | pauses={tr['pause_count']} | "
        f"healthy={'DA' if tr['healthy'] else 'NE'}"
    )
    print(f"CSV:  {csv_path}")
    print(f"JSON: {json_path}")
    print("="*78)


# ---------------------------------------------------------------------------
# CLI.
# ---------------------------------------------------------------------------
def parse_args():
    parser = argparse.ArgumentParser(
        description="Tello + OptiTrack 2.9.0: zamrznjen 2.8.6 orbit + 150 image capture za COLMAP/Gaussian Splatting."
    )
    parser.add_argument("--server-ip", default="127.0.0.1")
    parser.add_argument("--client-ip", default="127.0.0.1")
    transport = parser.add_mutually_exclusive_group()
    transport.add_argument("--unicast", dest="unicast", action="store_true", default=True)
    transport.add_argument("--multicast", dest="unicast", action="store_false")
    parser.add_argument("--rigid-body-id", type=int, default=1)

    parser.add_argument("--controller", choices=("pd",), default="pd")
    parser.add_argument("--kp-x", type=float, default=0.50)
    parser.add_argument("--kd-x", type=float, default=0.34)
    parser.add_argument("--kp-z", type=float, default=0.50)
    parser.add_argument("--kd-z", type=float, default=0.34)
    parser.add_argument("--bias-gamma-x", type=float, default=0.04)
    parser.add_argument("--bias-gamma-z", type=float, default=0.04)
    parser.add_argument("--bias-leak", type=float, default=0.30)
    parser.add_argument("--max-bias-speed", type=float, default=0.008)
    parser.add_argument("--max-horizontal-speed", type=float, default=0.045)
    parser.add_argument("--max-horizontal-rc", type=int, default=15)
    parser.add_argument("--horizontal-rc-slew", type=float, default=60.0)
    parser.add_argument("--control-enable-grace", type=float, default=CONTROL_ENABLE_GRACE_DEFAULT)
    parser.add_argument("--control-enable-ramp", type=float, default=CONTROL_ENABLE_RAMP_DEFAULT)

    # 2.8.1 circle geometry / trajectory.
    parser.add_argument("--circle-radius", type=float, default=DEFAULT_CIRCLE_RADIUS)
    parser.add_argument("--circle-angular-speed-deg-s", type=float, default=DEFAULT_CIRCLE_ANGULAR_SPEED_DEG_S)
    parser.add_argument("--circle-ramp-seconds", type=float, default=DEFAULT_CIRCLE_RAMP_SECONDS)
    parser.add_argument("--circle-max-horizontal-speed", type=float, default=0.10)
    parser.add_argument("--circle-max-horizontal-rc", type=int, default=45)
    parser.add_argument("--circle-horizontal-rc-slew", type=float, default=100.0)
    parser.add_argument("--direction", choices=("cw","ccw"), default="cw")
    parser.add_argument("--center-x", type=float, default=None)
    parser.add_argument("--center-z", type=float, default=None)
    parser.add_argument("--camera-yaw-offset-deg", type=float, default=0.0)
    parser.add_argument("--min-circle-radius", type=float, default=0.20)
    parser.add_argument("--max-circle-radius", type=float, default=0.60)
    parser.add_argument("--center-align-timeout", type=float, default=CENTER_ALIGNMENT_TIMEOUT_SECONDS)
    parser.add_argument("--center-align-error", type=float, default=CENTER_ALIGNMENT_MAX_ERROR_DEG)
    parser.add_argument("--center-align-rate", type=float, default=CENTER_ALIGNMENT_MAX_RATE_DEG_S)
    parser.add_argument("--max-path-error", type=float, default=0.18)
    parser.add_argument("--max-radial-error", type=float, default=0.18)
    parser.add_argument("--max-yaw-target-error", type=float, default=25.0)

    # Y 2.7.1: clean PD + asymmetric empirical actuator scale.
    parser.add_argument("--kp-y", type=float, default=0.65)
    parser.add_argument("--kd-y", type=float, default=0.36)
    parser.add_argument("--rc-per-effort-up", type=float, default=170.0)
    parser.add_argument("--rc-per-effort-down", type=float, default=200.0)
    parser.add_argument("--max-ud-up", type=int, default=20)
    parser.add_argument("--max-ud-down", type=int, default=18)
    parser.add_argument("--max-vertical-down-speed", type=float, default=0.110)
    parser.add_argument("--vertical-slew-rate", type=float, default=60.0)

    parser.add_argument("--settle-seconds", type=float, default=1.50)
    parser.add_argument("--reference-timeout", type=float, default=REFERENCE_TIMEOUT_SECONDS_DEFAULT)
    parser.add_argument("--min-battery", type=int, default=50)
    parser.add_argument("--pose-timeout", type=float, default=0.20)
    parser.add_argument("--short-tracking-grace", type=float, default=SHORT_TRACKING_GRACE_DEFAULT)
    parser.add_argument("--max-horizontal-distance", type=float, default=1.25)
    parser.add_argument("--max-air-displacement", type=float, default=0.18)
    parser.add_argument("--max-air-vertical-displacement", type=float, default=0.18)
    parser.add_argument("--max-height", type=float, default=1.20)
    parser.add_argument("--min-airborne-height", type=float, default=0.28)
    parser.add_argument("--max-flight-seconds", type=float, default=90.0)
    parser.add_argument("--max-takeoff-block-seconds", type=float, default=10.0)
    parser.add_argument("--takeoff-timeout", type=float, default=6.0)
    parser.add_argument("--startup-timeout", type=float, default=10.0)
    parser.add_argument("--print-hz", type=float, default=4.0)
    parser.add_argument(
        "--output-dir",
        default=os.path.join(os.path.dirname(os.path.abspath(__file__)), "circle_tests"),
    )
    parser.add_argument("--label", default="")
    values = parser.parse_args()

    if values.rigid_body_id < 1:
        parser.error("--rigid-body-id mora biti pozitiven.")
    if not 0.10 <= values.kp_x <= 1.20 or not 0.10 <= values.kp_z <= 1.20:
        parser.error("--kp-x/--kp-z morata biti med 0.10 in 1.20.")
    if not 0.0 <= values.kd_x <= 0.60 or not 0.0 <= values.kd_z <= 0.60:
        parser.error("--kd-x/--kd-z morata biti med 0 in 0.60.")
    if values.controller == "p" and (abs(values.kd_x) > 1e-12 or abs(values.kd_z) > 1e-12):
        # P način namenoma ignorira D, vendar uporabniku to jasno povemo.
        pass
    if not 0.0 <= values.bias_gamma_x <= 0.30 or not 0.0 <= values.bias_gamma_z <= 0.30:
        parser.error("--bias-gamma-x/z morata biti med 0 in 0.30.")
    if not 0.01 <= values.bias_leak <= 2.0:
        parser.error("--bias-leak mora biti med 0.01 in 2.0 1/s.")
    if not 0.001 <= values.max_bias_speed <= 0.015:
        parser.error("--max-bias-speed mora biti med 0.001 in 0.015 m/s.")
    if not 0.020 <= values.max_horizontal_speed <= 0.070:
        parser.error("--max-horizontal-speed mora biti med 0.020 in 0.070 m/s.")
    if not 8 <= values.max_horizontal_rc <= 22:
        parser.error("--max-horizontal-rc mora biti med 8 in 22.")
    if not 20.0 <= values.horizontal_rc_slew <= 100.0:
        parser.error("--horizontal-rc-slew mora biti med 20 in 100 RC/s.")
    if not 0.3 <= values.control_enable_grace <= 1.5:
        parser.error("--control-enable-grace mora biti med 0.3 in 1.5 s.")
    if not 0.0 <= values.control_enable_ramp <= 1.5:
        parser.error("--control-enable-ramp mora biti med 0 in 1.5 s.")

    if (values.center_x is None) != (values.center_z is None):
        parser.error("--center-x in --center-z morata biti podana skupaj ali pa nobeden.")
    if not 0.20 <= values.circle_radius <= 0.60:
        parser.error("--circle-radius mora biti med 0.20 in 0.60 m.")
    if not 1.0 <= values.circle_angular_speed_deg_s <= 12.0:
        parser.error("--circle-angular-speed-deg-s mora biti med 1 in 12 deg/s.")
    if not 0.0 <= values.circle_ramp_seconds <= 5.0:
        parser.error("--circle-ramp-seconds mora biti med 0 in 5 s.")
    if not 0.04 <= values.circle_max_horizontal_speed <= 0.14:
        parser.error("--circle-max-horizontal-speed mora biti med 0.04 in 0.14 m/s.")
    if not 15 <= values.circle_max_horizontal_rc <= 55:
        parser.error("--circle-max-horizontal-rc mora biti med 15 in 55.")
    if not 40.0 <= values.circle_horizontal_rc_slew <= 160.0:
        parser.error("--circle-horizontal-rc-slew mora biti med 40 in 160 RC/s.")
    if values.circle_radius * math.radians(values.circle_angular_speed_deg_s) > values.circle_max_horizontal_speed + 1.0e-9:
        parser.error("Tangencialna hitrost R*omega presega --circle-max-horizontal-speed.")
    if not 0.15 <= values.min_circle_radius < values.max_circle_radius <= 1.0:
        parser.error("Neveljaven min/max circle radius.")
    if not 2.0 <= values.center_align_timeout <= 20.0:
        parser.error("--center-align-timeout mora biti med 2 in 20 s.")
    if not 0.5 <= values.center_align_error <= 5.0:
        parser.error("--center-align-error mora biti med 0.5 in 5 deg.")
    if not 0.5 <= values.center_align_rate <= 8.0:
        parser.error("--center-align-rate mora biti med 0.5 in 8 deg/s.")
    if not 0.08 <= values.max_path_error <= 0.30:
        parser.error("--max-path-error mora biti med 0.08 in 0.30 m.")
    if not 0.08 <= values.max_radial_error <= 0.30:
        parser.error("--max-radial-error mora biti med 0.08 in 0.30 m.")
    if not 10.0 <= values.max_yaw_target_error <= 45.0:
        parser.error("--max-yaw-target-error mora biti med 10 in 45 deg.")
    if not -45.0 <= values.camera_yaw_offset_deg <= 45.0:
        parser.error("--camera-yaw-offset-deg mora biti med -45 in +45 deg.")

    if not 0.15 <= values.kp_y <= 1.0:
        parser.error("--kp-y mora biti med 0.15 in 1.0.")
    if not 0.0 <= values.kd_y <= 0.60:
        parser.error("--kd-y mora biti med 0 in 0.60.")
    if not 100.0 <= values.rc_per_effort_up <= 450.0:
        parser.error("--rc-per-effort-up mora biti med 100 in 450.")
    if not 100.0 <= values.rc_per_effort_down <= 450.0:
        parser.error("--rc-per-effort-down mora biti med 100 in 450.")
    if not 8 <= values.max_ud_up <= 30 or not 2 <= values.max_ud_down <= 18:
        parser.error("UD omejitvi sta zunaj dovoljenega območja.")
    if not 0.040 <= values.max_vertical_down_speed <= 0.120:
        parser.error("--max-vertical-down-speed mora biti med 0.040 in 0.120 m/s.")
    if not 20.0 <= values.vertical_slew_rate <= 100.0:
        parser.error("--vertical-slew-rate mora biti med 20 in 100 RC/s.")

    if not 0.50 <= values.settle_seconds <= 3.0:
        parser.error("--settle-seconds mora biti med 0.50 in 3.0 s.")
    if not 3.0 <= values.reference_timeout <= 12.0:
        parser.error("--reference-timeout mora biti med 3 in 12 s.")
    if not 50 <= values.min_battery <= 100:
        parser.error("--min-battery mora biti med 50 in 100%.")
    if not 0.10 <= values.pose_timeout <= 0.30:
        parser.error("--pose-timeout mora biti med 0.10 in 0.30 s.")
    if not 0.0 <= values.short_tracking_grace <= FRESH_CONTROL_POSE_AGE:
        parser.error(
            f"--short-tracking-grace mora biti med 0 in {FRESH_CONTROL_POSE_AGE:.3f} s."
        )
    if not 0.50 <= values.max_horizontal_distance <= 1.50:
        parser.error("--max-horizontal-distance mora biti med 0.50 in 1.50 m.")
    if not 0.08 <= values.max_air_displacement <= 0.25:
        parser.error("--max-air-displacement mora biti med 0.08 in 0.25 m.")
    if not 0.08 <= values.max_air_vertical_displacement <= 0.25:
        parser.error("--max-air-vertical-displacement mora biti med 0.08 in 0.25 m.")
    if not 0.70 <= values.max_height <= 1.50:
        parser.error("--max-height mora biti med 0.70 in 1.50 m.")
    if not 0.15 <= values.min_airborne_height <= 0.45:
        parser.error("--min-airborne-height mora biti med 0.15 in 0.45 m.")
    if not 45.0 <= values.max_flight_seconds <= 240.0:
        parser.error("--max-flight-seconds mora biti med 45 in 240 s.")
    if not 2.0 <= values.max_takeoff_block_seconds <= 15.0:
        parser.error("--max-takeoff-block-seconds mora biti med 2 in 15 s.")
    if not 2.0 <= values.takeoff_timeout <= 12.0:
        parser.error("--takeoff-timeout mora biti med 2 in 12 s.")
    if not 2.0 <= values.startup_timeout <= 30.0:
        parser.error("--startup-timeout mora biti med 2 in 30 s.")
    if not 1.0 <= values.print_hz <= CONTROL_HZ:
        parser.error("--print-hz mora biti med 1 in 20.")
    return values


# ---------------------------------------------------------------------------
# Main.
# ---------------------------------------------------------------------------
def main():
    global args, session_started_at, flight_ended_at, phase
    global flight_result, flight_reason, accepting_events

    args = parse_args()
    session_started_at = time.perf_counter()
    cached_telemetry = None
    flight_may_have_started = False
    drone = None
    client = NatNetClient()
    client.set_server_address(args.server_ip)
    client.set_client_address(args.client_ip)
    client.set_use_multicast(not args.unicast)
    if hasattr(client, "set_print_level"):
        client.set_print_level(0)
    client.rigid_body_listener = receive_rigid_body_frame
    if hasattr(client, "new_frame_listener"):
        client.new_frame_listener = receive_new_frame

    print("Zaganjam Tello/OptiTrack regulator 2.9.0: zamrznjen 2.8.6 orbit + 150 IMAGE CAPTURE.")
    print(
        f"NatNet server={args.server_ip} | client={args.client_ip} | "
        f"unicast={args.unicast} | rigid_body_id={args.rigid_body_id}"
    )
    print(
        f"XZ FROZEN PD | "
        f"KpX={args.kp_x:.3f}, KdX={args.kd_x:.3f} | "
        f"KpZ={args.kp_z:.3f}, KdZ={args.kd_z:.3f} | "
        f"hover v_world≤{args.max_horizontal_speed:.3f} m/s | RC≤{args.max_horizontal_rc} | "
        f"slew={args.horizontal_rc_slew:.0f} RC/s | filter tau XZ={VELOCITY_FILTER_TAU_XZ:.2f} s | Y={VELOCITY_FILTER_TAU_Y:.2f} s"
    )
    print(
        f"Flight plan: takeoff -> air reference -> grace {args.control_enable_grace:.2f} s -> "
        f"center align -> EN kontinuiran 360° krog + {CAPTURE_TARGET_IMAGES} slik -> zero RC -> land."
    )
    print("XZ bias: IZKLOPLJEN; frozen horizontalni regulator je čist PD.")
    print(
        f"Y CLEAN PD: Kp={args.kp_y:.2f}, Kd={args.kd_y:.2f} | "
        f"effort->RC up/down={args.rc_per_effort_up:.0f}/{args.rc_per_effort_down:.0f} | "
        f"UD=[-{args.max_ud_down},+{args.max_ud_up}] | brez I/GUARD/min-UD"
    )
    center_mode = "EXPLICIT" if args.center_x is not None else "AUTO pred dronom"
    expected_circle_seconds = 360.0 / args.circle_angular_speed_deg_s + 0.5*args.circle_ramp_seconds
    expected_tangential_speed = args.circle_radius * math.radians(args.circle_angular_speed_deg_s)
    print(
        f"CIRCLE: center={center_mode} | R(auto)={args.circle_radius:.2f} m | "
        f"direction={args.direction.upper()} | omega={args.circle_angular_speed_deg_s:.2f}°/s | "
        f"v_t≈{expected_tangential_speed:.3f} m/s | ramp={args.circle_ramp_seconds:.1f} s | "
        f"pričakovano≈{expected_circle_seconds:.0f} s."
    )
    print(
        f"CIRCLE AUTHORITY: world≤{args.circle_max_horizontal_speed:.3f} m/s | "
        f"RC≤{args.circle_max_horizontal_rc} | slew={args.circle_horizontal_rc_slew:.0f} RC/s | "
        f"yaw target-rate FF=LPF(ACTUAL ORBIT RATE, tau=0.80s) | yaw rate≤{MAX_YAW_RATE_COMMAND_DEG_S:.0f}°/s | yaw RC≤{MAX_YAW_RC}."
    )
    print(
        f"Reference: po najmanj {args.settle_seconds:.2f} s | stabilno≥{MINIMUM_STABLE_SECONDS:.2f} s | "
        f"vXZ≤{MAX_SETTLING_HORIZONTAL_SPEED:.3f} | |vY|≤{MAX_SETTLING_VERTICAL_SPEED:.3f} m/s | "
        f"rangeXZ≤{MAX_REFERENCE_HORIZONTAL_RANGE*1000:.0f} mm | rangeY≤{MAX_REFERENCE_VERTICAL_RANGE*1000:.0f} mm. "
        f"Brez urgent reference; timeout={args.reference_timeout:.1f} s."
    )
    print(
        f"Safety: battery≥{args.min_battery}% | tracking grace={args.short_tracking_grace*1000:.0f} ms | absolute XZ geofence={args.max_horizontal_distance:.2f} m | "
        f"pre-circle start error≤{args.max_air_displacement:.2f} m | path/radial≤{args.max_path_error:.2f}/{args.max_radial_error:.2f} m | "
        f"air Y={args.max_air_vertical_displacement:.2f} m | yaw-target≤{args.max_yaw_target_error:.0f}° | "
        f"max height={args.max_height:.2f} m | flight≤{args.max_flight_seconds:.0f} s."
    )

    accepting_events = True
    exit_code = 1
    try:
        if not client.run():
            raise RuntimeError("NatNet klienta ni bilo mogoče zagnati.")
        wait_for_fresh_pose()

        logger = getattr(Tello, "LOGGER", None)
        if logger is not None:
            logger.setLevel(logging.WARNING)
        drone = Tello()
        drone.connect()
        battery = drone.get_battery()
        print(f"Baterija Tella: {battery} %")
        if battery < args.min_battery:
            raise RuntimeError(f"Baterija {battery}% je pod zahtevano mejo {args.min_battery}%.")

        print(
            "Preveri: stabilna/teksturirana tla za Tello VPS, prosti propelerji, "
            "vidni markerji in varen celoten geofence."
        )
        geometry_text = (
            f"center=({args.center_x:+.3f},{args.center_z:+.3f}) m (explicit)"
            if args.center_x is not None
            else f"AUTO center {args.circle_radius:.2f} m pred začetnim yaw"
        )
        confirmation = input(
            f"ENTER potrdi 2.9.0 capture test: 1x360° + {CAPTURE_TARGET_IMAGES} slik, {geometry_text}, "
            f"{args.direction.upper()}, {args.circle_angular_speed_deg_s:.1f}°/s; q + ENTER prekliče: "
        )
        if confirmation.strip().lower() == "q":
            raise RuntimeError("Uporabnik je preklical vzlet.")

        # Capture je sekundaren sistem: napaka streama/mape ne sme preprečiti varnega leta.
        initialize_capture_session(drone, battery)

        phase = "ground_capture"
        capture_ground_reference()
        current_mapping(ground_yaw_deg)  # zgodnja validacija matrike
        flight_may_have_started = True
        run_controller(drone)
        flight_result = "COMPLETED"
        flight_reason = "Načrtovani kontinuirani 360° krog z yaw proti centru je bil dokončan."

    except KeyboardInterrupt:
        flight_result = "USER_ABORT" if flight_may_have_started else "CANCELLED"
        flight_reason = "Uporabnik je prekinil izvajanje s Ctrl+C oziroma tipko q."
        print(f"\nPREKINITEV: {flight_reason}")
    except Exception as error:
        flight_result = "SAFETY_ABORT" if flight_may_have_started else "CANCELLED"
        flight_reason = str(error)
        print(f"\nVARNOSTNA PREKINITEV: {flight_reason}")
    finally:
        if drone is not None:
            cached_telemetry = read_cached_telemetry(drone)
            if flight_may_have_started:
                if not try_landing(drone):
                    flight_result = "LANDING_FAILED"
                    flight_reason = "Pristanek ni bil potrjen niti po dveh poskusih."
            shutdown_capture_stream(drone)
            try:
                drone.end()
            except (Exception, KeyboardInterrupt) as error:
                print(f"Povezave s Tellom ni bilo mogoče zapreti: {error}")

        flight_ended_at = time.perf_counter() if flight_may_have_started else None
        try:
            save_capture_session()
        except Exception as error:
            print(f"OPOZORILO CAPTURE: buffered slik/metadata ni bilo mogoče shraniti: {error}")

        accepting_events = False
        shutdown = getattr(client, "shutdown", None)
        if callable(shutdown):
            try:
                shutdown()
            except Exception as error:
                print(f"NatNet klienta ni bilo mogoče ustaviti: {error}")
        try:
            summary = build_summary(cached_telemetry)
            csv_path, json_path = save_results(summary)
            print_summary(summary, csv_path, json_path)
            # INVALID je namenoma nonzero; uporabnik mora vedeti, da tuning evidence ni veljaven.
            exit_code = 0 if summary["result"] == "PASS" else 1
        except Exception as error:
            print(f"Rezultatov regulatorja ni bilo mogoče shraniti: {error}")
            exit_code = 1
    return exit_code


if __name__ == "__main__":
    sys.exit(main())

"""Camera calibration from recorded images and OptiTrack poses. Offline math only.

Conventions: every transform is named target_from_source and maps source coordinates to
target coordinates. World is Motive (Y up, metres). The camera frame is OpenCV
(x right, y down, z forward). Quaternions are xyzw. relative_delay_seconds is video
observation latency minus pose latency, exactly as consumed by PoseTimeline.match.
"""

from dataclasses import dataclass
import json
import math
from pathlib import Path

import numpy as np

# Below these the measurement does not constrain the result; it is rejected, not reported as good.
MIN_POSES = 12
MIN_AXIS_SPREAD_DEG = 8.0  # RMS, about +-11 deg of tilt
MAX_ROTATION_RMS_DEG = 3.0
MAX_TRANSLATION_RMS_M = 0.02
MAX_BOARD_SCALE_ERROR = 0.03
MAX_DELAY_INTERVAL_S = 0.05

EXTRINSIC_KEYS = ("relative_delay_seconds", "translation_body_m", "quaternion_body_from_camera_xyzw")


def rotation_matrix(quaternion_xyzw):
    q = np.asarray(quaternion_xyzw, dtype=float)
    x, y, z, w = q / np.linalg.norm(q)
    return np.array([[1 - 2 * (y * y + z * z), 2 * (x * y - w * z), 2 * (x * z + w * y)],
                     [2 * (x * y + w * z), 1 - 2 * (x * x + z * z), 2 * (y * z - w * x)],
                     [2 * (x * z - w * y), 2 * (y * z + w * x), 1 - 2 * (x * x + y * y)]])


def quaternion_xyzw(rotation):
    """Largest-component branch of the matrix-to-quaternion conversion; w >= 0."""
    m = np.asarray(rotation, dtype=float)
    trace = np.trace(m)
    squares = np.array([1 + 2 * m[0, 0] - trace, 1 + 2 * m[1, 1] - trace, 1 + 2 * m[2, 2] - trace, 1 + trace])
    k = int(np.argmax(squares))
    q = np.array([[squares[0], m[0, 1] + m[1, 0], m[0, 2] + m[2, 0], m[2, 1] - m[1, 2]],
                  [m[0, 1] + m[1, 0], squares[1], m[1, 2] + m[2, 1], m[0, 2] - m[2, 0]],
                  [m[0, 2] + m[2, 0], m[1, 2] + m[2, 1], squares[2], m[1, 0] - m[0, 1]],
                  [m[2, 1] - m[1, 2], m[0, 2] - m[2, 0], m[1, 0] - m[0, 1], squares[3]]])[k]
    return q / np.linalg.norm(q) * (1 if q[3] >= 0 else -1)


def _nearest_rotation(m):
    u, _, vt = np.linalg.svd(m)
    return (u * [1, 1, np.linalg.det(u @ vt)]) @ vt


def _angles_deg(rotations):
    # atan2 form stays accurate for small angles, unlike arccos of the trace.
    skew = np.stack([rotations[:, 2, 1] - rotations[:, 1, 2], rotations[:, 0, 2] - rotations[:, 2, 0],
                     rotations[:, 1, 0] - rotations[:, 0, 1]], axis=1)
    return np.degrees(np.arctan2(np.linalg.norm(skew, axis=1), np.trace(rotations, axis1=1, axis2=2) - 1))


def axis_spread_deg(rotations):
    """RMS rotation away from the best single rotation axis; zero for pure yaw motion."""
    mean = _nearest_rotation(rotations.sum(axis=0))
    relative = rotations @ mean.T
    vectors = np.stack([relative[:, 2, 1] - relative[:, 1, 2], relative[:, 0, 2] - relative[:, 2, 0],
                        relative[:, 1, 0] - relative[:, 0, 1]], axis=1) / 2
    singular = np.linalg.svd(vectors, compute_uv=False) / math.sqrt(len(vectors))
    return float(np.degrees(np.arcsin(min(1.0, singular[1]))))


def solve_rotations(world_from_body, target_from_camera):
    """Least-squares X, Z of world_from_body @ X = Z @ target_from_camera.

    X is body_from_camera and Z is world_from_target. Solve the linear system for both
    matrices at once, then project them onto rotations.
    """
    a, b = np.asarray(world_from_body), np.asarray(target_from_camera)
    eye = np.eye(3)
    # Row-major vec: vec(A X) = (A kron I) x, vec(Z B) = (I kron B^T) z.
    rows = [np.hstack([np.kron(p, eye), -np.kron(eye, q.T)]) for p, q in zip(a, b)]
    _, _, vt = np.linalg.svd(np.vstack(rows), full_matrices=False)
    x, z = vt[-1][:9].reshape(3, 3), vt[-1][9:].reshape(3, 3)
    if np.linalg.det(x) < 0:
        x, z = -x, -z
    x, z = _nearest_rotation(x), _nearest_rotation(z)
    for _ in range(5):  # Alternate the two closed-form rotation averages to a consistent pair.
        z = _nearest_rotation((a @ x @ b.transpose(0, 2, 1)).sum(axis=0))
        x = _nearest_rotation((a.transpose(0, 2, 1) @ z @ b).sum(axis=0))
    residual = _angles_deg((a @ x).transpose(0, 2, 1) @ (z @ b))
    return x, z, residual


@dataclass(frozen=True)
class HandEye:
    rotation_body_from_camera: np.ndarray
    translation_body_m: np.ndarray
    rotation_world_from_target: np.ndarray
    translation_world_m: np.ndarray
    scale: float
    rotation_residual_deg: np.ndarray
    translation_residual_m: np.ndarray
    axis_spread_deg: float
    translation_condition: float


def _skew(v):
    zero = np.zeros(len(v))
    return np.stack([zero, -v[:, 2], v[:, 1], v[:, 2], zero, -v[:, 0], -v[:, 1], v[:, 0], zero], axis=1).reshape(-1, 3, 3)


def _fit_positions(a, p, b, c, *, solve_offset):
    """Gauss-Newton on p_i + A_i t = s Z c_i + o using camera centres only.

    Tello video is electronically stabilized, so image rotation does not follow the body
    exactly (docs/lab/2026-12-21_kalibracija_na_letih.md). A stabilized crop changes the
    apparent rotation but not the camera centre, so rotations only initialize Z here.
    """
    z = solve_rotations(a, b)[1]
    t, scale, origin = np.zeros(3), 1.0, np.zeros(3)
    n = len(a)
    for _ in range(20):
        turned = c @ z.T
        design = np.zeros((3 * n, 10))
        design[:, 0] = turned.ravel()
        design[:, 1:4] = np.tile(np.eye(3), (n, 1))
        # Left perturbation Z <- exp(w) Z, linearized with the current scale.
        design[:, 4:7] = (-scale * _skew(turned)).reshape(-1, 3)
        if solve_offset:
            design[:, 7:] = -a.reshape(-1, 3)
        size = np.linalg.norm(design, axis=0)
        size[size == 0] = 1
        solution = np.linalg.lstsq(design / size, p.ravel(), rcond=1e-9)[0] / size
        scale, origin, t = solution[0], solution[1:4], solution[7:]
        angle = np.linalg.norm(solution[4:7])
        if angle < 1e-7:
            break
        step = solution[4:7] * min(1.0, 0.5 / angle)
        k = _skew(step[None])[0]
        angle = np.linalg.norm(step)
        z = (np.eye(3) + math.sin(angle) / angle * k + (1 - math.cos(angle)) / angle ** 2 * k @ k) @ z
    residual = np.linalg.norm(p + a @ t - scale * c @ z.T - origin, axis=1)
    active = design[:, :10 if solve_offset else 7] / size[:10 if solve_offset else 7]
    return z, t, float(scale), origin, residual, float(np.linalg.cond(active))


def hand_eye(world_from_body_r, world_from_body_t, target_from_camera_r, target_from_camera_t):
    """Solve camera extrinsics with a free target scale.

    A board with the declared square size must return scale 1. For an SfM model the
    scale is unknown and is recovered in the same solve.
    """
    a, p = np.asarray(world_from_body_r, dtype=float), np.asarray(world_from_body_t, dtype=float)
    b, c = np.asarray(target_from_camera_r, dtype=float), np.asarray(target_from_camera_t, dtype=float)
    if (len(a) < MIN_POSES or not a.shape == b.shape == (len(a), 3, 3) or not p.shape == c.shape == (len(a), 3)
            or not all(np.isfinite(v).all() for v in (a, p, b, c))):
        raise ValueError(f"Need at least {MIN_POSES} finite, matching body and camera poses.")
    spread = axis_spread_deg(a)
    if spread < MIN_AXIS_SPREAD_DEG:
        raise ValueError(f"Degenerate calibration motion: rotation about a second axis is {spread:.1f} deg, "
                         f"need {MIN_AXIS_SPREAD_DEG:g} deg. Tilt the drone in pitch and roll, not only yaw.")
    z, t, scale, origin, errors, condition = _fit_positions(a, p, b, c, solve_offset=True)
    if condition > 1e3 or scale <= 0:
        raise ValueError("Degenerate calibration motion: camera offset and scale are not observable.")
    x = _nearest_rotation((a.transpose(0, 2, 1) @ z @ b).sum(axis=0))
    residual = _angles_deg((a @ x).transpose(0, 2, 1) @ (z @ b))
    return HandEye(x, t, z, origin, scale, residual, errors, spread, condition)


def _match(timeline, times, delay):
    keep, rotations, positions = [], [], []
    for index, stamp in enumerate(times):
        match = timeline.match(stamp, relative_delay_seconds=delay)
        if match is not None:
            keep.append(index)
            rotations.append(rotation_matrix(match.pose.quaternion_xyzw))
            positions.append(match.pose.position_m)
    return np.array(keep, dtype=int), np.array(rotations), np.array(positions)


def estimate_delay(timeline, times, target_from_camera_r, target_from_camera_t, *, solve_offset=True,
                   low=-0.1, high=0.6, step=0.02):
    """Delay that makes camera centres and body positions agree best, with a 95 % half-width.

    Return (delay, half-width, position RMS in metres). solve_offset=False treats the camera
    offset as constant in the world; use it for a flight, whose tilt cannot reveal the offset.
    """
    b, c = np.asarray(target_from_camera_r, dtype=float), np.asarray(target_from_camera_t, dtype=float)
    times = np.asarray(times, dtype=float)

    def cost(delay):
        keep, a, p = _match(timeline, times, delay)
        if len(keep) < max(MIN_POSES, 0.5 * len(times)):
            return math.inf
        errors = _fit_positions(a, p, b[keep], c[keep], solve_offset=solve_offset)[4]
        # Refit without isolated wrong detections.
        good = errors <= 5 * np.median(errors)
        if good.sum() >= MIN_POSES and not good.all():
            errors[good] = _fit_positions(a[good], p[good], b[keep][good], c[keep][good], solve_offset=solve_offset)[4]
            errors[~good] = 0
        return float(np.sum(errors ** 2) / good.sum())

    grid = np.arange(low, high + step / 2, step)
    costs = np.array([cost(d) for d in grid])
    k = int(np.argmin(costs))
    if not np.isfinite(costs[k]):
        raise ValueError("Too few images have matching OptiTrack poses.")
    if k in (0, len(grid) - 1):
        raise ValueError(f"Delay is not observable: optimum on the search boundary {grid[k]:.2f} s.")
    # Golden-section refinement inside the bracketing cells.
    a, d = grid[k - 1], grid[k + 1]
    ratio = (math.sqrt(5) - 1) / 2
    left, right = d - ratio * (d - a), a + ratio * (d - a)
    f_left, f_right = cost(left), cost(right)
    while d - a > 5e-4:
        if f_left < f_right:
            d, right, f_right = right, left, f_left
            left = d - ratio * (d - a)
            f_left = cost(left)
        else:
            a, left, f_left = left, right, f_right
            right = a + ratio * (d - a)
            f_right = cost(right)
    best = (a + d) / 2
    minimum = cost(best)
    # Least-squares interval: the sum of squares grows by 3.84 residual variances at the 95 % bound.
    curvature = (cost(best - step) + cost(best + step) - 2 * minimum) / step ** 2
    variance = max(minimum, 1e-12) / 3
    half = math.sqrt(3.84 * variance / (len(times) * curvature / 2)) if 0 < curvature < math.inf else math.inf
    return best, half, math.sqrt(minimum)


def calibrate_extrinsics(timeline, times, target_from_camera_r, target_from_camera_t, *, known_scale=True):
    """Estimate delay, then extrinsics, and reject results the recording does not support."""
    times = np.asarray(times, dtype=float)
    b, c = np.asarray(target_from_camera_r, dtype=float), np.asarray(target_from_camera_t, dtype=float)
    delay, half, _ = estimate_delay(timeline, times, b, c)
    if half > MAX_DELAY_INTERVAL_S:
        raise ValueError(f"Delay is not observable: 95 % interval is +-{half:.3f} s. Move the drone faster.")
    keep, a, p = _match(timeline, times, delay)
    result = hand_eye(a, p, b[keep], c[keep])
    # One robust pass against isolated bad detections, then the final fit on the inliers.
    limit_r = max(3 * np.median(result.rotation_residual_deg), 0.2)
    limit_t = max(3 * np.median(result.translation_residual_m), 0.002)
    good = (result.rotation_residual_deg <= limit_r) & (result.translation_residual_m <= limit_t)
    if good.sum() < max(MIN_POSES, 0.7 * len(keep)):
        raise ValueError("Inconsistent board and OptiTrack poses.")
    if not good.all():
        result = hand_eye(a[good], p[good], b[keep][good], c[keep][good])
    quality = {
        "images": len(times), "matched": len(keep), "used": int(good.sum()),
        "rotation_rms_deg": float(np.sqrt(np.mean(result.rotation_residual_deg ** 2))),
        "translation_rms_m": float(np.sqrt(np.mean(result.translation_residual_m ** 2))),
        "axis_spread_deg": result.axis_spread_deg, "translation_condition": result.translation_condition,
        "target_scale": result.scale, "delay_95_half_width_s": half,
    }
    if quality["rotation_rms_deg"] > MAX_ROTATION_RMS_DEG or quality["translation_rms_m"] > MAX_TRANSLATION_RMS_M:
        raise ValueError(f"Hand-eye residual too large: {quality['rotation_rms_deg']:.2f} deg, "
                         f"{1000 * quality['translation_rms_m']:.1f} mm.")
    if known_scale and abs(result.scale - 1) > MAX_BOARD_SCALE_ERROR:
        raise ValueError(f"Board scale {result.scale:.3f} disagrees with the declared square size.")
    return {
        "relative_delay_seconds": float(delay),
        "translation_body_m": result.translation_body_m.tolist(),
        "quaternion_body_from_camera_xyzw": quaternion_xyzw(result.rotation_body_from_camera).tolist(),
    }, quality


def validate_intrinsics(data):
    """Return a checked OPENCV-model intrinsics dictionary."""
    keys = ("width", "height", "fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2")
    values = {key: data[key] for key in keys}
    if not all(type(v) in (int, float) and math.isfinite(v) for v in values.values()):
        raise ValueError("Camera intrinsics must be finite numbers.")
    w, h = values["width"], values["height"]
    if (w <= 0 or h <= 0 or not 0.2 * w < values["fx"] < 5 * w or not 0.9 < values["fx"] / values["fy"] < 1.1
            or not 0.25 * w < values["cx"] < 0.75 * w or not 0.25 * h < values["cy"] < 0.75 * h):
        raise ValueError("Implausible camera intrinsics.")
    return values


def load_calibration(path, *, require_extrinsics=False, body=None):
    """Read calibration.json and refuse incomplete, invalid or foreign values."""
    data = json.loads(Path(path).read_text(encoding="utf-8-sig"))
    if body is not None and data.get("rigid_body_id") not in (None, body):
        raise ValueError(f"Calibration belongs to rigid body {data['rigid_body_id']}, session uses {body}.")
    if "intrinsics" in data:
        validate_intrinsics(data["intrinsics"])
    if require_extrinsics:
        missing = [key for key in EXTRINSIC_KEYS if data.get(key) is None]
        if missing:
            raise ValueError(f"Calibration lacks {', '.join(missing)}.")
        delay, t, q = (data[key] for key in EXTRINSIC_KEYS)
        if (not math.isfinite(delay) or len(t) != 3 or len(q) != 4 or not all(map(math.isfinite, (*t, *q)))
                or not 1e-9 <= math.hypot(*q) < math.inf):
            raise ValueError("Invalid explicit camera calibration.")
    return data

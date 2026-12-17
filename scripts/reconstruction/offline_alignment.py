"""Robust camera-center alignment from COLMAP to OptiTrack metres."""

import csv

import numpy as np

Z_UP = np.array([[1, 0, 0], [0, 0, -1], [0, 1, 0]])


def fit(x, y):
    """Least-squares similarity with a proper rotation, including planar orbits."""
    a, b = x.mean(axis=0), y.mean(axis=0)
    u, s, vt = np.linalg.svd((y - b).T @ (x - a))
    if s[0] <= 0 or s[1] < 0.001 * s[0]:
        raise ValueError("Degenerate camera trajectory.")
    signs = np.array([1, 1, np.sign(np.linalg.det(u @ vt))])
    rotation = (u * signs) @ vt
    scale = (s @ signs) / np.sum((x - a) ** 2)
    return scale, rotation, b - scale * (rotation @ a)


def robust_similarity(x, y, threshold):
    if (
        x.shape != y.shape
        or x.shape[1:] != (3,)
        or not np.isfinite([x, y]).all()
        or not np.isfinite(threshold)
        or threshold <= 0
    ):
        raise ValueError("Expected finite 3D pairs and a positive metric threshold.")
    if len(x) < 6:
        raise ValueError("Need at least six synchronized camera centers.")

    def errors(indices):
        scale, rotation, offset = fit(x[indices], y[indices])
        return np.linalg.norm(scale * x @ rotation.T + offset - y, axis=1)

    rng = np.random.default_rng(0)
    best = (0, -np.inf)
    mask = None
    for _ in range(256):
        try:
            distances = errors(rng.choice(len(x), 3, replace=False))
        except ValueError:
            continue
        selected = distances <= threshold
        score = (int(selected.sum()), -np.sum(distances[selected] ** 2))
        if score > best:
            mask, best = selected, score

    for _ in range(10):
        if mask is None or mask.sum() < max(6, 0.7 * len(x)):
            raise ValueError("Insufficient consensus or degenerate camera trajectory.")
        residual = errors(mask)
        updated = residual <= threshold
        if np.array_equal(mask, updated):
            break
        mask = updated
    else:
        raise ValueError("Unstable alignment.")
    rms = np.sqrt(np.mean(residual[mask] ** 2))
    spread = np.linalg.norm(np.ptp(y[mask], axis=0))
    if (
        spread < 5 * threshold
        or rms > min(0.6 * threshold, 0.05 * spread)
        or any(len(np.unique(points[mask], axis=0)) < 6 for points in (x, y))
    ):
        raise ValueError("Inconsistent residuals or inadequate camera baseline.")
    return fit(x[mask], y[mask]), mask, residual


def align(centers, path, threshold):
    seen = set()
    poses = {}
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            name = row["filename"]
            if name in seen:
                raise ValueError(f"Duplicate pose for {name}")
            seen.add(name)
            if name not in centers or row["pose_matched"].lower() not in ("true", "1"):
                continue
            if row["pose_frame"] != "camera":
                raise ValueError("Expected synchronized camera poses. Apply extrinsics first.")
            poses[name] = [float(row[key]) for key in ("x_m", "y_m", "z_m")]
    if len(poses) < max(6, len(centers) / 2):
        raise ValueError("Too few registered images have synchronized camera poses.")
    x = np.array([centers[name] for name in poses], dtype=float)
    y = np.array(list(poses.values()))
    (scale, rotation, offset), mask, errors = robust_similarity(x, y, threshold)
    return {
        "camera_csv": str(path.resolve()),
        "pairs": len(x),
        "threshold_m": threshold,
        "inliers": int(mask.sum()),
        "rejected": [name for name, ok in zip(poses, mask) if not ok],
        "inlier_rmse_m": float(np.sqrt(np.mean(errors[mask] ** 2))),
        "residuals_m": dict(zip(poses, errors.tolist())),
        "scale_m": float(scale),
        "rotation": rotation.tolist(),
        "translation_m": offset.tolist(),
        "mujoco_from_optitrack": Z_UP.tolist(),
    }

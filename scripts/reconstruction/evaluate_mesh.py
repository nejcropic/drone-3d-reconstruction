"""Compare a reconstructed mesh with a reference CAD model: accuracy, completeness, Chamfer and F-score.

The registration is rigid. Scale errors stay in the result on purpose.
"""

import argparse
import json
from pathlib import Path

import numpy as np

SAMPLES = 60000
THRESHOLDS_M = (0.002, 0.005)
START_YAWS = 12
TRIM = 0.9  # share of closest pairs used by the registration; the rest may be missing or extra surface


def fit(source, target):
    a, b = source.mean(axis=0), target.mean(axis=0)
    u, _, vt = np.linalg.svd((source - a).T @ (target - b))
    rotation = vt.T @ np.diag([1, 1, np.sign(np.linalg.det(vt.T @ u.T))]) @ u.T
    return rotation, b - rotation @ a


def register(points, reference):
    """Trimmed point-to-point ICP from several yaw angles; both models must be upright (+Z)."""
    from scipy.spatial import cKDTree

    tree = cKDTree(reference)
    middle, target = ((p.min(axis=0) + p.max(axis=0)) / 2 for p in (points, reference))

    def refine(sample, rotation, translation, steps):
        previous = np.inf
        for _ in range(steps):
            distance, index = tree.query(sample @ rotation.T + translation)
            kept = np.argsort(distance)[: int(TRIM * len(distance))]
            error = float(np.sqrt(np.mean(distance[kept] ** 2)))
            if previous - error < 1e-7:
                break
            previous = error
            rotation, translation = fit(sample[kept], reference[index[kept]])
        return error, rotation, translation

    starts = []
    for yaw in np.arange(START_YAWS) * 2 * np.pi / START_YAWS:
        c, s = np.cos(yaw), np.sin(yaw)
        rotation = np.array([[c, -s, 0], [s, c, 0], [0, 0, 1.0]])
        starts.append(refine(points[:: max(1, len(points) // 1000)], rotation, target - rotation @ middle, 40))
    best = min(starts, key=lambda start: start[0])
    return refine(points[:: max(1, len(points) // 10000)], *best[1:], 200)[1:]


def compare(mesh, reference, *, registered=False, ignore_bottom_m=0.0):
    """Distances in metres. registered=True keeps both models in their given common frame.

    ignore_bottom_m leaves out the reference surface next to the support, which no camera can see.
    """
    import trimesh
    from scipy.spatial import cKDTree

    mesh, reference = (trimesh.load_mesh(m, process=False) if isinstance(m, (str, Path)) else m
                       for m in (mesh, reference))
    points, _ = trimesh.sample.sample_surface(mesh, SAMPLES, seed=0)
    truth, _ = trimesh.sample.sample_surface(reference, SAMPLES, seed=1)
    points, truth = np.asarray(points), np.asarray(truth)
    rotation, translation = np.eye(3), np.zeros(3)
    if not registered:
        # The unseen underside would otherwise pull the fit vertically.
        rotation, translation = register(points[points[:, 2] >= points[:, 2].min() + ignore_bottom_m],
                                         truth[truth[:, 2] >= reference.bounds[0, 2] + ignore_bottom_m])
        points = points @ rotation.T + translation
    floor = reference.bounds[0, 2] + ignore_bottom_m
    accuracy = cKDTree(truth).query(points[points[:, 2] >= floor])[0]
    completeness = cKDTree(points).query(truth[truth[:, 2] >= floor])[0]
    if not len(accuracy) or not len(completeness):
        raise ValueError("No surface above the ignored support region.")
    scores = {}
    for threshold in THRESHOLDS_M:
        precision, recall = np.mean(accuracy <= threshold), np.mean(completeness <= threshold)
        scores[f"f_score_{threshold * 1000:g}mm"] = float(2 * precision * recall / max(precision + recall, 1e-12))
    return {
        "accuracy_mean_m": float(accuracy.mean()),
        "completeness_mean_m": float(completeness.mean()),
        "chamfer_m": float((accuracy.mean() + completeness.mean()) / 2),
        "accuracy_p95_m": float(np.percentile(accuracy, 95)),
        "completeness_p95_m": float(np.percentile(completeness, 95)),
        **scores,
        "size_m": mesh.extents.tolist(),
        "reference_size_m": reference.extents.tolist(),
        "registration": {"rigid": not registered, "rotation": rotation.tolist(), "translation_m": translation.tolist()},
        "ignored_bottom_m": ignore_bottom_m,
    }


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("mesh", type=Path, help="For example export/visual.obj")
    parser.add_argument("reference", type=Path, help="CAD model in the same unit as --reference-unit-m, +Z up")
    parser.add_argument("output", type=Path, help="New JSON file; compare_workflows reads export/geometry.json")
    parser.add_argument("--reference-unit-m", type=float, default=0.001, help="0.001 for an STL in millimetres")
    parser.add_argument("--ignore-bottom-m", type=float, default=0.0)
    args = parser.parse_args(argv)
    import trimesh

    reference = trimesh.load_mesh(args.reference)
    reference.apply_scale(args.reference_unit_m)
    result = compare(args.mesh, reference, ignore_bottom_m=args.ignore_bottom_m)
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2)
    print(f"Chamfer {1000 * result['chamfer_m']:.2f} mm, F-score 2 mm {result['f_score_2mm']:.3f}")


if __name__ == "__main__":
    main()

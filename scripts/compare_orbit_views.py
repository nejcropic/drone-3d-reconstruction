"""Compare uniform, sharpest and hybrid selection on Jan's recorded orbit."""

import argparse
import csv
import json
from pathlib import Path
from statistics import median
from time import perf_counter

import cv2
import pycolmap


SECTOR_COUNT = 30
SECTOR_WIDTH = 360 / SECTOR_COUNT
HYBRID_HALF_WIDTH = 2.0


def largest_gap(angles):
    ordered = sorted(angles)
    return max(b - a for a, b in zip(ordered, ordered[1:] + [ordered[0] + 360]))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    source = Path("_old/DATASET/capture_20260826_172530").resolve()
    output = args.output.resolve()
    output.mkdir(parents=True, exist_ok=False)

    sectors = [[] for _ in range(SECTOR_COUNT)]
    with (source / "capture_metadata.csv").open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            if row["write_success"].lower() != "true":
                continue
            path = source / row["filename"]
            gray = cv2.imread(str(path), cv2.IMREAD_GRAYSCALE)
            if gray is None:
                raise ValueError(f"Cannot decode {path}")
            height, width = gray.shape
            # The marked tabletop occupies the lower center of the archive frames.
            roi = gray[round(0.88 * height):round(0.98 * height), width // 4:3 * width // 4]
            luminance = float(roi.mean())
            dark = float((roi <= 5).mean())
            bright = float((roi >= 250).mean())
            angle = float(row["actual_orbit_progress_deg"]) % 360
            sector = int(angle / SECTOR_WIDTH)
            sectors[sector].append({
                "name": path.name, "angle": angle,
                "sharpness": float(cv2.Laplacian(roi, cv2.CV_64F).var()),
                "mean_luminance": luminance, "dark_fraction": dark, "bright_fraction": bright,
                "exposure_ok": 35 <= luminance <= 220 and max(dark, bright) <= 0.20,
            })

    manifest = []
    for sector, candidates in enumerate(sectors):
        center = (sector + 0.5) * SECTOR_WIDTH
        exposed = [item for item in candidates if item["exposure_ok"]]
        uniform = min(candidates, key=lambda item: abs(item["angle"] - center), default=None)
        sharpest = max(exposed, key=lambda item: item["sharpness"], default=None)
        near_center = [item for item in exposed if abs(item["angle"] - center) <= HYBRID_HALF_WIDTH]
        hybrid = max(near_center, key=lambda item: (item["sharpness"], -abs(item["angle"] - center)),
                     default=None)
        manifest.append({"sector": sector, "center_deg": center, "candidates": len(candidates),
                         "exposure_passed": len(exposed), "hybrid_candidates": len(near_center),
                         "uniform": uniform, "sharpest": sharpest, "hybrid": hybrid})
    (output / "selection.json").write_text(json.dumps(manifest, indent=2) + "\n", encoding="utf-8")

    common = [row for row in manifest if row["hybrid"] is not None]
    if not common:
        raise ValueError("No sectors have an adequately exposed candidate within the hybrid window")
    summary = {
        "source_count": sum(len(items) for items in sectors),
        "hybrid_half_width_deg": HYBRID_HALF_WIDTH,
        "sectors_without_hybrid_candidate": [row["sector"] for row in manifest if row["hybrid"] is None],
        "empty_sectors": [row["sector"] for row in manifest if not row["candidates"]],
        "sectors_without_acceptable_exposure": [row["sector"] for row in manifest
                                                 if row["candidates"] and row["sharpest"] is None],
        "candidates_rejected_for_exposure": sum(row["candidates"] - row["exposure_passed"]
                                                for row in manifest),
        "groups": {},
    }
    for strategy in ("uniform", "sharpest", "hybrid"):
        chosen = [row[strategy] for row in common]
        names = [item["name"] for item in chosen]
        assert len(names) == len(set(names)) == len(common)
        print(f"{strategy}: {len(names)} images", flush=True)
        folder = output / strategy
        sparse = folder / "sparse"
        sparse.mkdir(parents=True)
        db = folder / "database.db"
        start = perf_counter()
        pycolmap.extract_features(db, source, image_names=names, camera_mode=pycolmap.CameraMode.SINGLE,
                                  extraction_options=pycolmap.FeatureExtractionOptions(num_threads=8),
                                  device=pycolmap.Device.cpu)
        pycolmap.match_exhaustive(db, matching_options=pycolmap.FeatureMatchingOptions(num_threads=8),
                                  device=pycolmap.Device.cpu)
        results = pycolmap.incremental_mapping(
            db, source, sparse, options=pycolmap.IncrementalPipelineOptions(num_threads=8, random_seed=0),
        )
        elapsed = perf_counter() - start
        model_id, model = max(results.items(), key=lambda item: item[1].num_reg_images())
        reconstructed = [model.image(i) for i in model.reg_image_ids()]
        target_counts = []
        target_tracks = set()
        for frame in reconstructed:
            camera = model.camera(frame.camera_id)
            observations = [
                point.point3D_id for point in frame.points2D if point.has_point3D()
                and 0.25 <= point.xy[0] / camera.width < 0.75
                and 0.88 <= point.xy[1] / camera.height < 0.98
            ]
            target_counts.append(len(observations))
            target_tracks.update(observations)
        with pycolmap.Database.open(db) as database:
            image_ids = {image.name: image.image_id for image in database.read_all_images()}
            pairs = [(image_ids[a], image_ids[b]) for a, b in zip(names, names[1:] + names[:1])]
            verified = [len(database.read_two_view_geometry(*pair).inlier_matches)
                        if database.exists_two_view_geometry(*pair) else 0 for pair in pairs]
        summary["groups"][strategy] = {
            "input": len(names), "registered": len(reconstructed), "models": len(results),
            "main_model": model_id, "points3D": model.num_points3D(),
            "mean_reprojection_error_px": model.compute_mean_reprojection_error(),
            "median_input_sharpness_roi": median(item["sharpness"] for item in chosen),
            "median_3D_observations_in_roi_per_registered_image": median(target_counts),
            "distinct_3D_points_observed_in_roi": len(target_tracks),
            "largest_angular_gap_deg": largest_gap([item["angle"] for item in chosen]),
            "weakest_pair_inliers": min(verified), "closure_pair_inliers": verified[-1],
            "seconds": round(elapsed, 2),
            "missing": sorted(set(names) - {frame.name for frame in reconstructed}),
        }
    summary["shared_images"] = sum(row["uniform"]["name"] == row["sharpest"]["name"] for row in common)
    summary["shared_uniform_hybrid_images"] = sum(
        row["uniform"]["name"] == row["hybrid"]["name"] for row in common
    )
    report = json.dumps(summary, indent=2) + "\n"
    (output / "rezultat.json").write_text(report, encoding="utf-8")
    print(report, flush=True)


if __name__ == "__main__":
    main()

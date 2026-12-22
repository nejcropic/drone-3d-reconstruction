"""Summarize acquisition and reconstruction metrics without re-running a workflow."""

import argparse
import csv
import hashlib
import json
import math
from pathlib import Path

from scripts.reconstruction.process_orbit import fingerprint, load


def optional(path):
    return load(path) if path.is_file() else {}


def test_signature(dataset):
    """An exact image-content set ID, not a proof of independent camera poses."""
    transforms = optional(dataset / "transforms.json")
    names = transforms.get("test_filenames", [])
    if not names or len(set(names)) != len(names):
        return None
    digests = []
    for name in names:
        image = (dataset / name).resolve()
        if not image.is_relative_to(dataset.resolve()) or not image.is_file():
            return None
        digests.append(fingerprint(image))
    return hashlib.sha256("\n".join(sorted(digests)).encode()).hexdigest()


def ratio(numerator, denominator):
    if numerator is None or denominator is None or denominator <= 0:
        return None
    return numerator / denominator


def duration(result):
    start, end = result.get("control_start"), result.get("control_end")
    if isinstance(start, (int, float)) and isinstance(end, (int, float)) and math.isfinite(end-start) and end >= start:
        return end - start
    return None


def summarize(work):
    work = Path(work).resolve()
    manifest = load(work / "workflow.json")
    reconstruction = work / "reconstruction"
    quality = optional(reconstruction / "quality.json")
    prepared = manifest["prepared"]
    analysis = optional(Path(prepared["analysis"]) / "summary.json") if prepared.get("analysis") else {}
    result = optional(Path(manifest["input"]["source"]) / "result.json") if not manifest["input"]["images_only"] else {}
    sparse, evaluation = quality.get("sparse", {}), quality.get("evaluate", {})
    sync, align, export = (quality.get(key, {}) for key in ("sync", "align", "export"))
    validation, failure = quality.get("validate", {}), quality.get("failure", {})
    size = export.get("size_m", [None] * 3)
    flight, dense = analysis.get("flight_metrics", {}), quality.get("dense", {})
    orbit = {k: flight.get(k) or {} for k in ("orbit_position_error_m", "orbit_yaw_error_deg", "loop_period_s")}
    reference = validation.get("reference_m")
    # Written by scripts.reconstruction.evaluate_mesh against a CAD model.
    geometry = optional(reconstruction / "export/geometry.json")
    return {
        "workflow": str(work), "source": manifest["input"]["source"],
        "synthetic": analysis.get("synthetic", result.get("synthetic")),
        "landing_confirmed": analysis.get("landing_confirmed", result.get("landing_confirmed")),
        "reference_completed": analysis.get("reference_completed", result.get("reference_completed")),
        "termination": analysis.get("termination", result.get("termination")),
        "control_duration_s": duration(result),
        "position_rmse_m": analysis.get("position_rmse_m"), "yaw_rmse_deg": analysis.get("yaw_rmse_deg"),
        "tracking_valid_fraction": analysis.get("tracking_valid_fraction"),
        "measured_sweep_deg": analysis.get("measured_sweep_deg"),
        "angular_coverage_deg": analysis.get("angular_coverage_deg"),
        "orbit_position_rmse_m": orbit["orbit_position_error_m"].get("rmse"),
        "orbit_yaw_rmse_deg": orbit["orbit_yaw_error_deg"].get("rmse"),
        "settling_time_s": flight.get("settling_time_s"),
        "loop_period_p95_s": orbit["loop_period_s"].get("p95"),
        "longest_tracking_gap_s": flight.get("longest_tracking_gap_s"),
        "battery_used_percent": flight.get("battery_used_percent"),
        "median_selected_sharpness": analysis.get("median_selected_sharpness"),
        "missing_views": len(analysis["missing_views"]) if analysis.get("missing_views") is not None else None,
        "saved_frames": result.get("saved_frames"), "selected_images": len(prepared["image_names"]),
        "registered_images": sparse.get("registered"),
        "registration_fraction": ratio(sparse.get("registered"), sparse.get("input")),
        "sparse_points": sparse.get("points"), "reprojection_error_px": sparse.get("mean_reprojection_error_px"),
        "pose_matches": sync.get("matched"), "alignment_inliers": align.get("inliers"),
        "alignment_rmse_m": align.get("inlier_rmse_m"), "scale_m": align.get("scale_m"),
        "psnr_db": evaluation.get("psnr"), "ssim": evaluation.get("ssim"), "lpips": evaluation.get("lpips"),
        "test_images": evaluation.get("test_images"),
        "test_set_sha256": test_signature(reconstruction / "dataset") if evaluation else None,
        "mesh_size_x_m": size[0], "mesh_size_y_m": size[1], "mesh_size_z_m": size[2],
        "size_error_max_m": max(abs(a - b) for a, b in zip(size, reference)) if reference else None,
        "mesh_method": dense.get("method"), "mesh_duration_s": dense.get("duration_s"),
        "mesh_object_psnr_db": dense.get("object_psnr"), "mesh_object_ssim": dense.get("object_ssim"),
        "sparse_duration_s": sparse.get("duration_s"), "train_duration_s": quality.get("train", {}).get("duration_s"),
        "train_peak_gpu_memory_mb": quality.get("train", {}).get("peak_gpu_memory_mb"),
        "chamfer_m": geometry.get("chamfer_m"), "f_score_2mm": geometry.get("f_score_2mm"),
        "f_score_5mm": geometry.get("f_score_5mm"),
        "visual_faces": export.get("visual_faces"), "collision_faces": export.get("collision_faces"),
        "collision_probe": validation.get("collision_probe"),
        "independent_size_reference": validation.get("reference_m") is not None if validation else None,
        "completed_stages": ",".join(key for key in quality if key != "failure"),
        "failed_stage": failure.get("stage"), "failure": failure.get("error"),
    }


def compare(workflows, output):
    workflows = [Path(p).resolve() for p in workflows]
    output = Path(output).resolve()
    if not workflows or len(set(workflows)) != len(workflows):
        raise ValueError("Provide distinct workflow directories.")
    if any(output.is_relative_to(p) for p in (*workflows, *(Path(p).resolve() for p in ("data", "_old", ".git", ".venv", ".uv-cache")))):
        raise ValueError("Choose a separate unprotected report directory.")
    rows = [summarize(path) for path in workflows]
    signatures = [r["test_set_sha256"] for r in rows]
    comparable = None if len(rows) < 2 or any(s is None for s in signatures) else len(set(signatures)) == 1
    report = {"workflows": rows, "identical_test_image_sets": comparable,
              "limitations": ["Missing values are unmeasured, not zero.",
                              "Identical test image sets do not establish independently estimated geometry.",
                              "Metrics on different test image sets are descriptive, not a controlled comparison.",
                              "Synthetic records and partial captures must be distinguished from physical results."]}
    output.mkdir(parents=True, exist_ok=False)
    (output / "comparison.json").write_text(json.dumps(report, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    with (output / "comparison.csv").open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=rows[0])
        writer.writeheader()
        writer.writerows(rows)
    return report


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("workflows", nargs="+", type=Path)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    report = compare(args.workflows, args.output)
    print(f"Compared {len(report['workflows'])} workflows; identical test images: {report['identical_test_image_sets']}")


if __name__ == "__main__":
    main()

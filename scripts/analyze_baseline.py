"""Read-only baseline audit; writes only to a separate output directory.

Run: python scripts/analyze_baseline.py --output tmp/review/baseline
Central ROI scores are a reproducible proxy, NOT object segmentation.
"""

import argparse
import csv
import hashlib
import json
from pathlib import Path
import struct

import cv2
import numpy as np
from PIL import Image, ImageDraw


def measure_images(session, metadata):
    metrics, hashes = [], set()
    for row in metadata:
        path = session / row["filename"]
        image = cv2.imread(str(path))
        if image is None:
            raise ValueError(f"Cannot decode {path}")
        gray = cv2.cvtColor(image, cv2.COLOR_BGR2GRAY)
        h, w = gray.shape
        roi = gray[h // 4:3 * h // 4, w // 4:3 * w // 4]
        metrics.append({"filename": path.name, "width": w, "height": h,
                        "sharpness_full": float(cv2.Laplacian(gray, cv2.CV_64F).var()),
                        "sharpness_center_proxy": float(cv2.Laplacian(roi, cv2.CV_64F).var()),
                        "brightness": float(gray.mean()),
                        "dark_fraction": float((gray <= 5).mean()),
                        "bright_fraction": float((gray >= 250).mean())})
        hashes.add(hashlib.sha256(path.read_bytes()).hexdigest())
    return metrics, hashes


def write_contact_sheet(path, session, metadata, progress):
    selected = [int(np.argmin(abs(progress - angle))) for angle in range(0, 360, 30)]
    sheet = Image.new("RGB", (4 * 320, 3 * 265), "#eeeeee")
    draw = ImageDraw.Draw(sheet)
    for i, index in enumerate(selected):
        row = metadata[index]
        pixels = cv2.imread(str(session / row["filename"]))
        thumb = Image.fromarray(cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB))
        thumb.thumbnail((320, 240))
        x, y = (i % 4) * 320, (i // 4) * 265
        sheet.paste(thumb, (x, y))
        draw.text((x + 5, y + 242), f'#{index+1} | {progress[index]:.1f} deg', fill="black")
    sheet.save(path, quality=90)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--source", type=Path, default=Path("_old"))
    parser.add_argument("--output", type=Path, default=Path("tmp/review/baseline"))
    args = parser.parse_args()
    source, output = args.source.resolve(), args.output.resolve()
    if output == source or source in output.parents:
        parser.error("Output must be outside the original source directory.")
    output.mkdir(parents=True, exist_ok=True)
    session = source / "DATASET/capture_20260826_172530"
    with (session / "capture_metadata.csv").open(encoding="utf-8-sig", newline="") as f:
        metadata = list(csv.DictReader(f))
    with (source / "REZULTATI/finalni_let_2_9_1.csv").open(encoding="utf-8-sig", newline="") as f:
        flight = list(csv.DictReader(f))
    metrics, hashes = measure_images(session, metadata)
    with (output / "image_quality.csv").open("w", encoding="utf-8", newline="") as f:
        writer = csv.DictWriter(f, fieldnames=list(metrics[0]))
        writer.writeheader()
        writer.writerows(metrics)
    progress = np.array([float(r["actual_orbit_progress_deg"]) for r in metadata])
    times = np.array([float(r["circle_elapsed_s"]) for r in metadata])
    write_contact_sheet(output / "contact_sheet.jpg", session, metadata, progress)
    # Standard COLMAP little-endian binary counts; do not execute any config.
    reconstruction = source / "REKONSTRUKCIJA"
    counts = {}
    for filename in ("cameras.bin", "images.bin", "points3D.bin", "frames.bin", "rigs.bin"):
        with (reconstruction / "colmap_sparse" / filename).open("rb") as f:
            counts[filename] = struct.unpack("<Q", f.read(8))[0]
    transforms = json.loads((reconstruction / "transforms.json").read_text())
    def stats(values):
        return {"min": float(min(values)), "median": float(np.median(values)),
                "max": float(max(values))}
    report = {
        "image_count": len(metrics), "metadata_rows": len(metadata), "flight_rows": len(flight),
        "dimensions": sorted({(m["width"], m["height"]) for m in metrics}),
        "duplicate_jpeg_bytes": len(metrics) - len(hashes),
        "actual_angle_spacing_deg": stats(np.diff(progress)),
        "capture_time_spacing_s": stats(np.diff(times)),
        "capture_pose_age_ms": stats([float(r["pose_age_ms"]) for r in metadata]),
        "nominal_slot_overshoot_deg": stats(progress - np.array([float(r["scheduled_progress_deg"]) for r in metadata])),
        "sharpness_full": stats([m["sharpness_full"] for m in metrics]),
        "sharpness_center_proxy": stats([m["sharpness_center_proxy"] for m in metrics]),
        "brightness": stats([m["brightness"] for m in metrics]),
        "colmap_counts": counts, "transforms_frames": len(transforms["frames"]),
        "transforms_example": transforms["frames"][0]["file_path"],
        "rms_radial_mm_from_csv": float(np.sqrt(np.mean([float(r["radial_error"])**2 for r in flight])) * 1000),
        "rms_y_mm_from_csv": float(np.sqrt(np.mean([float(r["ey"])**2 for r in flight])) * 1000),
        "flight_last_elapsed_s": float(flight[-1]["elapsed"]),
        "lowest_center_proxy": sorted(metrics, key=lambda m: m["sharpness_center_proxy"])[:5],
    }
    text = json.dumps(report, indent=2)
    (output / "report.json").write_text(text + "\n", encoding="utf-8")
    print(text)


if __name__ == "__main__":
    main()

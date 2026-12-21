"""Restore the full-resolution inputs for Jan's archived COLMAP model."""

import argparse
import csv
import json
from pathlib import Path
from shutil import copyfile

import numpy as np


def main():
    from PIL import Image

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args()
    archive = Path("_old").resolve()
    output = args.output.resolve()
    if output == archive or archive in output.parents:
        parser.error("Output must be outside the archive.")
    reconstruction = archive / "REKONSTRUKCIJA"
    capture = archive / "DATASET/capture_20260826_172530"
    transforms = json.loads((reconstruction / "transforms.json").read_text(encoding="utf-8"))
    frames = {frame["file_path"]: frame for frame in transforms["frames"]}
    with (capture / "capture_metadata.csv").open(encoding="utf-8-sig", newline="") as stream:
        captures = sorted(row["filename"] for row in csv.DictReader(stream)
                          if row["write_success"].casefold() == "true")
    expected_names = [f"images/frame_{idx:05}.jpg" for idx in range(1, len(captures) + 1)]
    if len(captures) != 150 or len(set(captures)) != 150 or len(transforms["frames"]) != 150:
        raise ValueError("Expected 150 unique captures and 150 archived camera poses.")
    if set(frames) != set(expected_names) or sorted(path.name for path in capture.glob("*.jpg")) != captures:
        raise ValueError("Archived frames and capture metadata do not match the expected filename sequence.")

    size = (transforms["w"], transforms["h"])
    for name, frame_path in zip(captures, expected_names, strict=True):
        matrix = np.asarray(frames[frame_path]["transform_matrix"], dtype=float)
        if matrix.shape != (4, 4) or not np.isfinite(matrix).all():
            raise ValueError(f"Invalid pose for {frame_path}")
        rotation = matrix[:3, :3]
        if not (
            np.allclose(rotation.T @ rotation, np.eye(3))
            and np.isclose(np.linalg.det(rotation), 1)
            and np.allclose(matrix[3], [0, 0, 0, 1])
        ):
            raise ValueError(f"Invalid camera rotation for {frame_path}")
        with Image.open(capture / name) as photo:
            if photo.format != "JPEG" or photo.size != size:
                raise ValueError(f"Image size or encoding does not match the camera model: {name}")
            photo.load()

    output.mkdir(parents=True, exist_ok=False)
    copyfile(reconstruction / "sparse_pc.ply", output / "sparse_pc.ply")
    write_dataset(output, capture, captures, expected_names, transforms)


def write_dataset(output, capture, captures, expected_names, transforms, *, splits=None, folders=None):
    """Copy images and write transforms.json with explicit splits. folders overrides the source per image."""
    if splits is None:
        # Jan's 150 stills are about 2.4 deg apart, so single neighbours are distinct views.
        splits = [{2: "val", 7: "test"}.get(index % 10, "train") for index in range(len(captures))]
    assigned, splits = splits, {"train": [], "val": [], "test": []}
    mapping = []
    for name, frame_path, split in zip(captures, expected_names, assigned, strict=True):
        splits[split].append(frame_path)
        mapping.append((name, frame_path, split))
    transforms.update({f"{split}_filenames": paths for split, paths in splits.items()})
    (output / "images").mkdir()
    for name, frame_path, _ in mapping:
        copyfile(Path((folders or {}).get(name, capture)) / name, output / frame_path)
    (output / "transforms.json").write_text(json.dumps(transforms, indent=2) + "\n", encoding="utf-8")
    with (output / "image_mapping.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(["archive_filename", "dataset_path", "split"])
        writer.writerows(mapping)
    print({split: len(paths) for split, paths in splits.items()})


if __name__ == "__main__":
    main()

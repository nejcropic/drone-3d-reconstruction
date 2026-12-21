"""Resume offline reconstruction of a physical orbit or an existing image folder."""

import argparse
import csv
import hashlib
import json
import math
import shutil
from pathlib import Path
from uuid import uuid4

from drone_capture.capture.calibration import EXTRINSIC_KEYS, load_calibration


PROFILES = {
    "basic": ("sparse", "dataset"),
    "visual": ("sparse", "dataset", "train", "gaussian", "evaluate"),
    "metric": ("sparse", "dataset", "sync", "align", "dense", "export", "validate"),
    "full": ("sparse", "dataset", "train", "gaussian", "evaluate", "sync", "align", "dense", "export", "validate"),
}
IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}


def load(path):
    return json.loads(path.read_text(encoding="utf-8-sig"))


def save(path, data):
    temp = path.with_name(f"{path.name}-{uuid4().hex}.tmp")
    temp.write_text(json.dumps(data, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    temp.replace(path)


def image_names(folder):
    return sorted(p.name for p in folder.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)


def fingerprint(path):
    with path.open("rb") as stream:
        return hashlib.file_digest(stream, "sha256").hexdigest()


def selected_frames(analysis, output):
    """Use exactly the selected filenames, including images without pose matches."""
    names = set(image_names(analysis / "images"))
    seen, rows = set(), []
    with (analysis / "views.csv").open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            if row["selected"].lower() != "true":
                continue
            name = row["filename"]
            if name not in names or name in seen:
                raise ValueError("Inconsistent selected image manifest.")
            seen.add(name)
            if row["observed_monotonic_seconds"]:
                stamp = float(row["observed_monotonic_seconds"])
                if math.isfinite(stamp):
                    rows.append((name, stamp))
    if names != seen:
        raise ValueError("Selected image files differ from views.csv.")
    with output.open("x", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerow(("filename", "observed_monotonic_seconds"))
        writer.writerows(rows)
    return len(rows)


def session_body(session):
    with (session / "poses.csv").open(encoding="utf-8-sig", newline="") as stream:
        row = next(csv.DictReader(stream), None)
    return int(row["rigid_body_id"]) if row and row.get("rigid_body_id") else None


def calibration_args(path, body=None):
    data = load_calibration(path, require_extrinsics=True, body=body)
    delay, translation, rotation = (data[key] for key in EXTRINSIC_KEYS)
    return ["--relative-delay-seconds", str(delay), "--translation-body-m", *map(str, translation),
            "--quaternion-body-from-camera-xyzw", *map(str, rotation),
            # The delay is valid only on the clock it was measured with.
            "--source-clock" if data.get("pose_clock") == "source" else "--coalesce-receive-times"]


def prepare(source, work, *, images_only, delay, stride, strategy="views", calibration=None):
    if images_only:
        return {"images": str(source), "image_names": image_names(source), "analysis": None}
    # Reuse the physical runner's selection and sparse model when compatible.
    analysis = source / "analysis"
    summary_path = analysis / "summary.json"
    summary = load(summary_path) if summary_path.is_file() else {}
    digest = fingerprint(calibration) if calibration else None
    if (summary.get("assumed_delay_seconds") != delay or summary.get("selection_strategy", "views") != strategy
            or summary.get("calibration_sha256") != digest
            or not (analysis / "images").is_dir() or not (analysis / "views.csv").is_file()):
        from scripts.reconstruction.analyze_physical_orbit import analyze

        analysis = work / "selection"
        analyze(source, analysis, delay=delay, select_only=True, strategy=strategy, calibration=calibration)
    images = analysis / "images"
    names = image_names(images)
    count = selected_frames(analysis, work / "selected_frames.csv")
    info = load(analysis / "summary.json").get("reconstruction", {})
    reused = None
    if info.get("status") == "registered" and stride == 1:
        model = analysis / "colmap" / "sparse" / str(info["model"])
        if (all((model / name).is_file() for name in ("images.bin", "cameras.bin", "points3D.bin"))
                and info.get("input") == len(names)):
            reused = {k: v for k, v in info.items() if k != "status"}
            reused.update(source=str(images.resolve()), model_path=str(model.resolve()))
    return {"images": str(images.resolve()), "image_names": names, "analysis": str(analysis.resolve()),
            "timestamped_images": count, "reused_sparse": reused}


def process(source, work, *, profile="basic", images_only=False, selection_delay=None, stride=1,
            calibration=None, camera_csv=None, mesh=None, bounds=None, size_m=None, colmap="colmap",
            train_iterations=None, nerfstudio_bin=None, strategy="views", holdout=None, dense_cpu=False):
    from scripts.reconstruction import reconstruct

    source, work = Path(source).resolve(), Path(work).resolve()
    calibration = Path(calibration).resolve() if calibration else None
    holdout = Path(holdout).resolve() if holdout else None
    if selection_delay is None:
        selection_delay = load(calibration).get("relative_delay_seconds", 0.) if calibration and not images_only else 0.
    if not source.is_dir() or not math.isfinite(selection_delay) or stride < 1:
        raise ValueError("Invalid source, selection delay or stride.")
    if holdout and not holdout.is_dir():
        raise ValueError("Missing folder with shared test images.")
    if work.is_relative_to(source) or any(work.is_relative_to(Path(p).resolve()) for p in ("data", "_old", ".git", ".venv", ".uv-cache")):
        raise ValueError("Choose a separate unprotected work directory.")
    if train_iterations is not None and (type(train_iterations) is not int or train_iterations <= 0):
        raise ValueError("Training iterations must be a positive integer.")
    visual = profile in ("visual", "full")
    metric = profile in ("metric", "full")
    if calibration and camera_csv:
        raise ValueError("Choose calibration or an existing camera CSV, not both.")
    if metric and not camera_csv and (images_only or not calibration):
        raise ValueError("Metric workflow requires explicit camera poses or physical-session camera calibration.")
    if metric and camera_csv and not Path(camera_csv).is_file():
        raise ValueError("Missing camera CSV.")
    if metric and not camera_csv and not (source / "poses.csv").is_file():
        raise ValueError("Missing physical pose CSV.")
    if metric and mesh and not Path(mesh).is_file():
        raise ValueError("Missing external mesh.")
    if metric and (bounds is None or size_m is None):
        raise ValueError("Metric object export requires explicit crop bounds and measured XYZ size.")
    if metric and (len(bounds) != 6 or not all(map(math.isfinite, bounds))
                   or any(a >= b for a, b in zip(bounds[:3], bounds[3:]))
                   or len(size_m) != 3 or not all(math.isfinite(v) and v > 0 for v in size_m)):
        raise ValueError("Invalid metric crop or reference size.")
    cal_args = calibration_args(calibration, session_body(source)) if metric and calibration else []
    config = {"source": str(source), "images_only": images_only, "selection_delay_seconds": selection_delay,
              "stride": stride, "strategy": strategy,
              "calibration_sha256": fingerprint(calibration) if calibration else None,
              "holdout_sha256": {n: fingerprint(holdout / n) for n in image_names(holdout)} if holdout else None}
    work.mkdir(parents=True, exist_ok=True)
    manifest_path = work / "workflow.json"
    if manifest_path.exists():
        manifest = load(manifest_path)
        if manifest["input"] != config:
            raise ValueError("Source or selection changed; use a new work directory.")
    else:
        if any(work.iterdir()):
            raise ValueError("Expected an empty workflow directory.")
        try:
            prepared = prepare(source, work, images_only=images_only, delay=selection_delay, stride=stride,
                               strategy=strategy, calibration=calibration)
        except BaseException:
            # Leave the folder empty as found, so the corrected command can run again.
            shutil.rmtree(work / "selection", ignore_errors=True)
            (work / "selected_frames.csv").unlink(missing_ok=True)
            raise
        prepared["image_sha256"] = {name: fingerprint(Path(prepared["images"]) / name)
                                    for name in prepared["image_names"]}
        manifest = {"input": config, "prepared": prepared}
        save(manifest_path, manifest)
    prepared = manifest["prepared"]
    images = Path(prepared["images"])
    if (image_names(images) != prepared["image_names"]
            or any(fingerprint(images / name) != digest for name, digest in prepared["image_sha256"].items())):
        raise ValueError("Prepared image set changed; use a new work directory.")
    if len(prepared["image_names"][::stride]) < 3:
        raise ValueError("Need at least three prepared input images.")
    reconstruction = work / "reconstruction"
    quality = reconstruction / "quality.json"
    if not quality.exists() and prepared.get("reused_sparse") and not holdout:
        reconstruction.mkdir(exist_ok=False)
        save(quality, {"sparse": prepared["reused_sparse"]})
    if visual:
        previous = manifest.get("visual", {})
        if train_iterations is None:
            train_iterations = previous.get("train_iterations")
        if previous and previous.get("train_iterations") != train_iterations:
            raise ValueError("Training iterations changed; use a new work directory.")
        completed = load(quality).get("train") if quality.exists() else None
        if completed is not None and completed.get("requested_iterations") != train_iterations:
            raise ValueError("Completed training uses different iterations; use a new work directory.")
        manifest["visual"] = {"train_iterations": train_iterations}
        save(manifest_path, manifest)
    if metric:
        options = {"calibration_args": cal_args, "camera_csv": str(Path(camera_csv).resolve()) if camera_csv else None,
                   "mesh": str(Path(mesh).resolve()) if mesh else None, "bounds": list(bounds), "size_m": list(size_m),
                   "camera_sha256": fingerprint(Path(camera_csv)) if camera_csv else None,
                   "poses_sha256": fingerprint(source / "poses.csv") if not camera_csv else None,
                   "frames_sha256": fingerprint(work / "selected_frames.csv") if not camera_csv else None,
                   "mesh_sha256": fingerprint(Path(mesh)) if mesh else None}
        if "metric" in manifest and manifest["metric"] != options:
            raise ValueError("Metric inputs changed; use a new work directory.")
        manifest["metric"] = options
        save(manifest_path, manifest)
    stages = [s for s in PROFILES[profile] if not (s == "sync" and camera_csv or s == "dense" and mesh)]
    for stage in stages:
        report = load(quality) if quality.exists() else {}
        if stage in report:
            print(f"Reuse completed stage: {stage}")
            continue
        args = [str(reconstruction), stage, "--images", str(images), "--stride", str(stride)]
        if stage in ("train", "gaussian", "evaluate") and nerfstudio_bin is not None:
            args += ["--nerfstudio-bin", str(Path(nerfstudio_bin).resolve())]
        if stage == "train" and train_iterations is not None:
            args += ["--train-iterations", str(train_iterations)]
        if stage == "sparse" and calibration and "intrinsics" in load(calibration):
            args += ["--calibration", str(calibration)]
        if stage == "sparse" and holdout:
            args += ["--holdout", str(holdout)]
        if stage == "sync":
            args += ["--pose-csv", str(source / "poses.csv"), "--frame-csv", str(work / "selected_frames.csv"),
                     *cal_args]
        if stage == "align" and camera_csv:
            args += ["--camera-csv", str(Path(camera_csv).resolve())]
        if stage == "dense":
            args += ["--dense-cpu", "--bounds", *map(str, bounds)] if dense_cpu else ["--colmap", colmap]
        if stage == "export":
            args += ["--bounds", *map(str, bounds)]
            if mesh:
                args += ["--mesh", str(Path(mesh).resolve())]
        if stage == "validate":
            args += ["--size-m", *map(str, size_m)]
        reconstruct.main(args)
    return load(quality)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("source", type=Path)
    parser.add_argument("work", type=Path)
    parser.add_argument("--profile", choices=PROFILES, default="basic")
    parser.add_argument("--images-only", action="store_true")
    parser.add_argument("--strategy", choices=("views", "interval"), default="views",
                        help="views: improved image selection; interval: evenly spaced baseline.")
    parser.add_argument("--selection-delay", type=float, help="Default: measured delay from --calibration, else 0.")
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--train-iterations", type=int)
    parser.add_argument("--nerfstudio-bin", type=Path)
    parser.add_argument("--holdout", type=Path, help="Folder with test images shared by all compared workflows.")
    parser.add_argument("--dense-cpu", action="store_true", help="Stereo depth on the CPU instead of CUDA COLMAP.")
    for name in ("calibration", "camera-csv", "mesh"):
        parser.add_argument("--" + name, type=Path)
    parser.add_argument("--bounds", type=float, nargs=6)
    parser.add_argument("--size-m", type=float, nargs=3)
    parser.add_argument("--colmap", default="colmap")
    process(**vars(parser.parse_args(argv)))


if __name__ == "__main__":
    main()

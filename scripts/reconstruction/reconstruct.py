"""Run offline reconstruction stages in order, or resume from completed prerequisites."""

import argparse
import json
import math
import subprocess
import shutil
from pathlib import Path
from uuid import uuid4

from drone_capture.capture.calibration import load_calibration
from scripts.reconstruction import offline_colmap

STAGES = ("sparse", "dataset", "train", "gaussian", "evaluate", "dense", "sync", "align", "export", "validate")


def require(**values):
    for name, value in values.items():
        if value is None:
            raise ValueError(f"Missing --{name.replace('_', '-')}")


def nerfstudio_command(name, directory=None):
    """Use a separate Nerfstudio installation, without changing PATH globally."""
    if directory is None:
        return name
    candidate = shutil.which(str(Path(directory).resolve() / name))
    if candidate is None:
        raise FileNotFoundError(f"Missing executable {name} in {directory}")
    return candidate


def validate_visual_dataset(dataset):
    """Reject absent, overlapping or missing explicit splits before training."""
    transforms = json.loads((dataset / "transforms.json").read_text(encoding="utf-8"))
    root = dataset.resolve()
    known = {frame["file_path"] for frame in transforms["frames"]}
    seen = set()
    counts = {}
    for split in ("train", "val", "test"):
        names = transforms.get(f"{split}_filenames", [])
        if not names or len(set(names)) != len(names) or seen.intersection(names):
            raise ValueError(f"Missing or overlapping {split} split.")
        for name in names:
            path = (root / name).resolve()
            if name not in known or not path.is_relative_to(root) or not path.is_file():
                raise ValueError(f"Invalid {split} image: {name}")
        seen.update(names)
        counts[split] = len(names)
    if seen != known:
        raise ValueError("Explicit splits do not cover the dataset.")
    return counts


def run(stage, args, report, out):
    work = out.parent
    if stage == "sparse":
        require(images=args.images)
        intrinsics = load_calibration(args.calibration)["intrinsics"] if args.calibration else None
        return offline_colmap.sparse(args.images.resolve(), out, args.stride, intrinsics=intrinsics,
                                     holdout=args.holdout.resolve() if args.holdout else None)
    if stage == "sync":
        from scripts.reconstruction.synchronize_video import synchronize

        params = {
            "pose_csv": args.pose_csv,
            "frame_csv": args.frame_csv,
            "relative_delay_seconds": args.relative_delay_seconds,
            "translation_body_m": args.translation_body_m,
            "quaternion_body_from_camera_xyzw": args.quaternion_body_from_camera_xyzw,
        }
        require(**params)
        count, matched, _ = synchronize(**params, output_csv=out / "camera.csv",
                                       coalesce_receive_times=args.coalesce_receive_times,
                                       source_clock=args.source_clock)
        return {"frames": count, "matched": matched}
    if stage in ("dense", "dataset"):
        info = report["sparse"]
        model = Path(info["model_path"]) if "model_path" in info else work / "sparse/sparse" / str(info["model"])
        source = Path(info["source"])
        if stage == "dense":
            return offline_colmap.dense(source, model, out, args.colmap)
        return offline_colmap.dataset(source, model, out, holdout=info.get("holdout"))
    if stage == "train":
        require(dataset=report.get("dataset"))
        counts = validate_visual_dataset(work / "dataset")
        command = [nerfstudio_command("ns-train", args.nerfstudio_bin), "splatfacto",
                   "--data", work / "dataset", "--output-dir", out, "--vis", "tensorboard"]
        if args.train_iterations is not None:
            command += ["--max-num-iterations", str(args.train_iterations)]
        subprocess.run(command, check=True)
        (config,) = out.rglob("config.yml")
        return {"config": str(config.relative_to(work)), "requested_iterations": args.train_iterations,
                "split_counts": counts}
    if stage == "gaussian":
        subprocess.run(
            [nerfstudio_command("ns-export", args.nerfstudio_bin), "gaussian-splat", "--load-config", work / report["train"]["config"], "--output-dir", out],
            check=True,
        )
        (ply,) = out.glob("*.ply")
        return {"file": ply.name, "frame": "Nerfstudio training"}
    if stage == "evaluate":
        transforms = json.loads((work / "dataset/transforms.json").read_text(encoding="utf-8"))
        if not transforms.get("test_filenames"):
            raise ValueError("No held-out test images in dataset.")
        path = out / "metrics.json"
        subprocess.run([nerfstudio_command("ns-eval", args.nerfstudio_bin), "--load-config", work / report["train"]["config"],
                        "--output-path", path], check=True)
        metrics = json.loads(path.read_text(encoding="utf-8"))["results"]
        if not all(isinstance(metrics.get(k), (int, float)) and math.isfinite(metrics[k])
                   for k in ("psnr", "ssim", "lpips")):
            raise ValueError("Missing or nonfinite reconstruction quality metrics.")
        return {"file": path.name, "test_images": len(transforms["test_filenames"]),
                "split": "test", **{k: metrics[k] for k in ("psnr", "ssim", "lpips")}}
    if stage == "align":
        from scripts.reconstruction.offline_alignment import align

        poses = args.camera_csv
        if poses is None:
            require(sync=report.get("sync"))
            poses = work / "sync/camera.csv"
        return align(report["dataset"]["centers"], poses, args.threshold_m)
    from scripts.reconstruction import offline_mesh

    if stage == "export":
        mesh = args.mesh
        if mesh is None:
            require(dense=report.get("dense"))
            mesh = work / "dense/mesh.ply"
        return offline_mesh.export(mesh, report["align"], out, args.bounds)
    return offline_mesh.validate(work / "export/model.xml", report["export"], args.size_m, args.tolerance_m)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("work", type=Path)
    parser.add_argument("stages", nargs="+", choices=STAGES)
    for option in ("images", "calibration", "holdout", "camera-csv", "pose-csv", "frame-csv", "mesh"):
        parser.add_argument("--" + option, type=Path)
    parser.add_argument("--stride", type=int, default=1)
    parser.add_argument("--train-iterations", type=int)
    parser.add_argument("--nerfstudio-bin", type=Path)
    parser.add_argument("--session", type=Path, help="Use recorded images, frame times, poses and calibration.")
    parser.add_argument("--colmap", default="colmap")
    parser.add_argument("--relative-delay-seconds", type=float)
    clock = parser.add_mutually_exclusive_group()
    clock.add_argument("--coalesce-receive-times", action="store_true")
    clock.add_argument("--source-clock", action="store_true", help="The delay was measured on the source clock.")
    parser.add_argument("--translation-body-m", type=float, nargs=3)
    parser.add_argument("--quaternion-body-from-camera-xyzw", type=float, nargs=4)
    parser.add_argument("--threshold-m", type=float, default=0.03)
    parser.add_argument("--bounds", type=float, nargs=6)
    parser.add_argument("--size-m", type=float, nargs=3)
    parser.add_argument("--tolerance-m", type=float, default=0.005)
    args = parser.parse_args(argv)
    if args.train_iterations is not None and args.train_iterations <= 0:
        parser.error("--train-iterations must be positive.")
    if args.session:
        calibration = json.loads((args.session / "calibration.json").read_text(encoding="utf-8"))
        args.images = args.images or args.session / "images"
        args.pose_csv = args.pose_csv or args.session / "poses.csv"
        args.frame_csv = args.frame_csv or args.session / "frames.csv"
        for key in ("relative_delay_seconds", "translation_body_m", "quaternion_body_from_camera_xyzw"):
            if getattr(args, key) is None:
                setattr(args, key, calibration[key])
        args.source_clock = calibration.get("pose_clock") == "source"
        if args.calibration is None and "intrinsics" in calibration:
            args.calibration = args.session / "calibration.json"
    work = args.work.resolve()
    for path in (Path("_old"), Path("data"), args.images):
        if path and work.is_relative_to(path.resolve()):
            parser.error("Use a separate work directory outside the images, data and archive.")
    path = work / "quality.json"
    if path.exists():
        report = json.loads(path.read_text(encoding="utf-8"))
    else:
        work.mkdir(parents=True, exist_ok=True)
        if any(work.iterdir()):
            parser.error("Use an empty directory or an existing reconstruction.")
        report = {}
    for stage in args.stages:
        out = work / stage
        if stage in report:
            raise FileExistsError(f"Stage already completed: {stage}")
        out.mkdir()
        try:
            result = run(stage, args, report, out)
            print(stage, {k: v for k, v in result.items() if k != "centers"})
            report[stage] = result
            if report.get("failure", {}).get("stage") == stage:
                del report["failure"]
        except Exception as error:
            failed = work / f"{stage}-failed-{uuid4().hex}"
            out.rename(failed)
            report["failure"] = {"stage": stage, "error": str(error), "directory": failed.name}
            raise
        finally:
            temp = work / f"quality-{uuid4().hex}.tmp"
            temp.write_text(json.dumps(report, indent=2, allow_nan=False), encoding="utf-8")
            temp.replace(path)


if __name__ == "__main__":
    main()

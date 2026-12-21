"""Shared CPU sparse reconstruction and Nerfstudio conversion."""

import subprocess
import time

import numpy as np

IMAGE_SUFFIXES = {".jpg", ".jpeg", ".png"}
# Exhaustive matching closes every loop. Above this count its quadratic cost dominates on a CPU.
EXHAUSTIVE_LIMIT = 120
CIRCULAR_OVERLAP = 12
# Views closer than this in both direction and position share one split.
GROUP_ANGLE_DEG = 2.0
GROUP_BASELINE = 0.02  # fraction of the camera-to-scene distance


def image_names(folder, stride=1):
    return sorted(p.name for p in folder.iterdir() if p.is_file() and p.suffix.lower() in IMAGE_SUFFIXES)[::stride]


def circular_pairs(names, overlap=CIRCULAR_OVERLAP):
    """Neighbours in capture order, including the last-to-first loop closure, plus sparse long-range pairs."""
    n = len(names)
    steps = {*range(1, overlap + 1), *(2 ** k for k in range(4, n.bit_length()))}
    pairs = {tuple(sorted((i, (i + step) % n))) for i in range(n) for step in steps if step < n}
    return [(names[i], names[j]) for i, j in sorted(pairs)]


def _camera_options(intrinsics):
    import pycolmap

    options = pycolmap.ImageReaderOptions()
    if intrinsics is not None:
        options.camera_model = "OPENCV"
        options.camera_params = ",".join(str(intrinsics[k]) for k in ("fx", "fy", "cx", "cy", "k1", "k2", "p1", "p2"))
    return options


def _mapping_options(intrinsics):
    import pycolmap

    options = pycolmap.IncrementalPipelineOptions(num_threads=-1, random_seed=0)
    if intrinsics is not None:
        # A measured calibration is not a starting guess for a small, weakly constraining image set.
        options.ba_refine_focal_length = options.ba_refine_extra_params = False
        options.mapper.abs_pose_refine_focal_length = options.mapper.abs_pose_refine_extra_params = False
    return options


def _extract(db, source, names, intrinsics, camera_id=None):
    import pycolmap

    reader = _camera_options(intrinsics)
    if camera_id is not None:
        reader.existing_camera_id = camera_id
    pycolmap.extract_features(db, source, image_names=names, camera_mode=pycolmap.CameraMode.SINGLE,
                              reader_options=reader, device=pycolmap.Device.cpu)


def _match_pairs(db, pairs, path):
    import pycolmap

    path.write_text("\n".join(f"{a} {b}" for a, b in pairs) + "\n", encoding="utf-8")
    pycolmap.match_image_pairs(db, pairing_options=pycolmap.ImportedPairingOptions(match_list_path=str(path)),
                               device=pycolmap.Device.cpu)


def reconstruct(source, names, folder, *, matching="auto", intrinsics=None):
    import pycolmap

    if matching not in ("auto", "exhaustive", "circular"):
        raise ValueError("Expected auto, exhaustive or circular matching.")
    if any(any(c.isspace() for c in name) for name in names):
        raise ValueError("Image names must not contain spaces.")
    sparse = folder / "sparse"
    sparse.mkdir(parents=True)
    db = folder / "database.db"
    _extract(db, source, names, intrinsics)
    if matching == "auto":
        matching = "exhaustive" if len(names) <= EXHAUSTIVE_LIMIT else "circular"
    if matching == "exhaustive":
        pycolmap.match_exhaustive(db, device=pycolmap.Device.cpu)
    else:
        _match_pairs(db, circular_pairs(names), folder / "pairs.txt")
    results = pycolmap.incremental_mapping(db, source, sparse, options=_mapping_options(intrinsics))
    if not results:
        raise ValueError("No sparse model registered. Check overlap, texture and sharpness of the selected images.")
    return results


def _best(results):
    return max(results.items(), key=lambda item: (item[1].num_reg_images(), item[1].num_points3D()))


def sparse(source, output, stride, *, matching="auto", intrinsics=None, holdout=None):
    """Image-only SfM. holdout images are registered afterwards against the fixed model."""
    if stride < 1:
        raise ValueError("Need a positive stride.")
    names = image_names(source, stride)
    if len(names) < 3:
        raise ValueError("Need at least three input images.")
    started = time.monotonic()
    results = reconstruct(source, names, output, matching=matching, intrinsics=intrinsics)
    index, model = _best(results)
    registered = sorted(model.image(i).name for i in model.reg_image_ids())
    info = {
        "source": str(source),
        "stride": stride,
        "input": len(names),
        "registered": len(registered),
        "missing": sorted(set(names) - set(registered)),
        "models": len(results),
        "model": int(index),
        "points": model.num_points3D(),
        "mean_reprojection_error_px": model.compute_mean_reprojection_error(),
        "mean_track_length": model.compute_mean_track_length(),
        "matching": matching,
        "intrinsics": "calibrated" if intrinsics is not None else "estimated",
        "duration_s": time.monotonic() - started,
    }
    if holdout is not None:
        info["holdout"] = register_holdout(holdout, names, output, index)
    return info


def register_holdout(holdout, train_names, output, model_index):
    """Pose shared test images without letting them change the training cameras.

    Both strategies are then judged on the same photographs, each in its own model frame.
    """
    import pycolmap

    names = image_names(holdout)
    if not names or set(names) & set(train_names):
        raise ValueError("Holdout images must exist and must not share names with training images.")
    db = output / "database.db"
    base = output / "sparse" / str(model_index)
    (camera_id,) = pycolmap.Reconstruction(base).cameras
    _extract(db, holdout, names, None, camera_id)
    _match_pairs(db, [(a, b) for a in names for b in train_names], output / "holdout_pairs.txt")
    target = output / "with_holdout"
    target.mkdir()
    options = pycolmap.IncrementalPipelineOptions(num_threads=-1, random_seed=0, fix_existing_frames=True,
                                                  multiple_models=False, constant_cameras={camera_id})
    models = pycolmap.incremental_mapping(db, holdout, target, options=options, input_path=base)
    posed = {i.name for model in models.values() for i in model.images.values() if i.has_pose}
    registered = sorted(posed.intersection(names))
    if not registered:
        raise ValueError("No holdout image could be registered. Capture them with the same object and lighting.")
    return {"source": str(holdout), "model_path": str(target), "input": len(names), "registered": registered}


def split_views(names, centers, directions, scene_center):
    """Assign capture-ordered view groups to train, val and test.

    Nearly identical neighbours stay together, so a test view never has a twin in training.
    """
    centers, directions = np.asarray(centers, dtype=float), np.asarray(directions, dtype=float)
    distance = float(np.median(np.linalg.norm(centers - scene_center, axis=1)))
    groups, anchor = [], None
    for i in range(len(names)):
        near = anchor is not None and (
            np.degrees(np.arccos(np.clip(directions[i] @ directions[anchor], -1, 1))) < GROUP_ANGLE_DEG
            and np.linalg.norm(centers[i] - centers[anchor]) < GROUP_BASELINE * distance)
        if near:
            groups[-1].append(i)
        else:
            groups.append([i])
            anchor = i
    if len(groups) < 3:
        raise ValueError("Need at least three distinct viewpoints for train, val and test splits.")
    if len(groups) >= 8:
        assigned = [{2: "val", 7: "test"}.get(k % 10, "train") for k in range(len(groups))]
    else:
        assigned = ["train"] * len(groups)
        assigned[len(groups) // 3], assigned[2 * len(groups) // 3] = "val", "test"
    return {names[i]: split for group, split in zip(groups, assigned) for i in group}, len(groups)


def _transforms(scene, names):
    """OpenCV camera axes to OpenGL. World and sparse points stay in COLMAP coordinates."""
    images = {image.name: image for image in scene.images.values() if image.has_pose}
    poses = {}
    for name in names:
        pose = np.eye(4)
        pose[:3] = images[name].cam_from_world().inverse().matrix()
        poses[name] = pose @ np.diag([1.0, -1, -1, 1])
    return poses


def dataset(source, model, out, *, holdout=None):
    import pycolmap

    from scripts.reconstruction.prepare_jan_splatfacto import write_dataset

    scene = pycolmap.Reconstruction(model)
    (camera,) = scene.cameras.values()
    params = list(map(float, camera.params))
    if camera.model_name == "SIMPLE_RADIAL":
        f, cx, cy, k1 = params
        fx, fy, k2, p1, p2 = f, f, 0, 0, 0
    elif camera.model_name == "OPENCV":
        fx, fy, cx, cy, k1, k2, p1, p2 = params
    else:
        raise ValueError("Expected one shared SIMPLE_RADIAL or OPENCV camera.")
    names = sorted(image.name for image in scene.images.values() if image.has_pose)
    if len(set(names)) != len(names) or any((source / name).resolve().parent != source.resolve() for name in names):
        raise ValueError("Expected unique local image names.")
    poses = _transforms(scene, names)
    centers = {name: poses[name][:3, 3].tolist() for name in names}
    points = np.array([p.xyz for p in scene.points3D.values()])
    splits, groups = split_views(names, list(centers.values()), [-poses[n][:3, 2] for n in names],
                                 np.median(points, axis=0) if len(points) else np.zeros(3))
    folders = {}
    if holdout is not None:
        # The shared photographs replace the internal test views, which return to training.
        splits = {name: "train" if split == "test" else split for name, split in splits.items()}
        extra = holdout["registered"]
        poses.update(_transforms(pycolmap.Reconstruction(holdout["model_path"]), extra))
        folders = dict.fromkeys(extra, holdout["source"])
        splits.update(dict.fromkeys(extra, "test"))
    ordered = [*names, *folders]
    transforms = {
        "camera_model": "OPENCV", "w": camera.width, "h": camera.height,
        "fl_x": fx, "fl_y": fy, "cx": cx, "cy": cy, "k1": k1, "k2": k2, "p1": p1, "p2": p2,
        "frames": [{"file_path": "images/" + name, "transform_matrix": poses[name].tolist()} for name in ordered],
        "ply_file_path": "sparse_pc.ply",
    }
    scene.export_PLY(out / "sparse_pc.ply")
    write_dataset(out, source, ordered, ["images/" + name for name in ordered], transforms,
                  splits=[splits[name] for name in ordered], folders=folders)
    test = np.array([poses[n][:3, 3] for n in ordered if splits[n] == "test"])
    train = np.array([poses[n][:3, 3] for n in ordered if splits[n] == "train"])
    nearest = np.linalg.norm(test[:, None] - train[None], axis=2).min(axis=1)
    distance = np.median(np.linalg.norm(train - np.median(points, axis=0), axis=1)) if len(points) else np.nan
    counts = {split: sum(v == split for v in splits.values()) for split in ("train", "val", "test")}
    return {"centers": centers, "camera_model": camera.model_name, "view_groups": groups, "split_counts": counts,
            "shared_holdout": holdout is not None,
            # Interpolation difficulty of the test views; tiny values mean an uninformative test.
            "test_to_train_baseline_ratio": float(np.median(nearest) / distance) if np.isfinite(distance) else None}


def dense(source, model, out, colmap):
    def execute(command, *args):
        subprocess.run([colmap, command, *args], check=True)

    execute("image_undistorter", "--image_path", source, "--input_path", model, "--output_path", out)
    execute("patch_match_stereo", "--workspace_path", out, "--PatchMatchStereo.geom_consistency", "1")
    execute("stereo_fusion", "--workspace_path", out, "--input_type", "geometric", "--output_path", out / "fused.ply")
    execute("poisson_mesher", "--input_path", out / "fused.ply", "--output_path", out / "mesh.ply")
    return {"bytes": (out / "mesh.ply").stat().st_size}

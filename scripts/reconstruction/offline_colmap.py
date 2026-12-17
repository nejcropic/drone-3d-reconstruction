"""Shared CPU sparse reconstruction and Nerfstudio conversion."""

import subprocess

import numpy as np


def reconstruct(source, names, folder):
    import pycolmap

    sparse = folder / "sparse"
    sparse.mkdir(parents=True)
    db = folder / "database.db"
    pycolmap.extract_features(
        db,
        source,
        image_names=names,
        camera_mode=pycolmap.CameraMode.SINGLE,
        extraction_options=pycolmap.FeatureExtractionOptions(num_threads=8),
        device=pycolmap.Device.cpu,
    )
    pycolmap.match_exhaustive(
        db, matching_options=pycolmap.FeatureMatchingOptions(num_threads=8), device=pycolmap.Device.cpu
    )
    results = pycolmap.incremental_mapping(
        db,
        source,
        sparse,
        options=pycolmap.IncrementalPipelineOptions(num_threads=8, random_seed=0),
    )
    if not results:
        raise ValueError("No sparse model registered.")
    return results


def sparse(source, output, stride):
    if stride < 1:
        raise ValueError("Need a positive stride.")
    names = sorted(p.name for p in source.iterdir() if p.is_file() and p.suffix.lower() in {".jpg", ".jpeg", ".png"})[
        ::stride
    ]
    if len(names) < 3:
        raise ValueError("Need at least three input images.")
    results = reconstruct(source, names, output)
    index, model = max(results.items(), key=lambda item: item[1].num_reg_images())
    registered = sorted(model.image(i).name for i in model.reg_image_ids())
    return {
        "source": str(source),
        "stride": stride,
        "input": len(names),
        "registered": len(registered),
        "missing": sorted(set(names) - set(registered)),
        "models": len(results),
        "model": int(index),
        "points": model.num_points3D(),
        "mean_reprojection_error_px": model.compute_mean_reprojection_error(),
    }


def dataset(source, model, out):
    import pycolmap

    from scripts.reconstruction.prepare_jan_splatfacto import write_dataset

    scene = pycolmap.Reconstruction(model)
    (camera,) = scene.cameras.values()
    if camera.model_name != "SIMPLE_RADIAL":
        raise ValueError("Expected the shared SIMPLE_RADIAL camera.")
    f, cx, cy, k = map(float, camera.params)
    frames = []
    centers = {}
    for image in sorted(scene.images.values(), key=lambda item: item.name):
        if image.name in centers or (source / image.name).resolve().parent != source:
            raise ValueError("Expected unique local image names.")
        # OpenCV camera axes to OpenGL. World and sparse points stay in COLMAP coordinates.
        pose = np.eye(4)
        pose[:3] = image.cam_from_world().inverse().matrix()
        pose[:, 1:3] *= -1
        centers[image.name] = pose[:3, 3].tolist()
        frames.append({"file_path": "images/" + image.name, "transform_matrix": pose.tolist()})
    transforms = {
        "camera_model": "OPENCV",
        "w": camera.width,
        "h": camera.height,
        "fl_x": f,
        "fl_y": f,
        "cx": cx,
        "cy": cy,
        "k1": k,
        "k2": 0,
        "p1": 0,
        "p2": 0,
        "frames": frames,
        "ply_file_path": "sparse_pc.ply",
    }
    scene.export_PLY(out / "sparse_pc.ply")
    write_dataset(out, source, list(centers), [frame["file_path"] for frame in frames], transforms)
    return {"centers": centers, "camera_model": camera.model_name}


def dense(source, model, out, colmap):
    def execute(command, *args):
        subprocess.run([colmap, command, *args], check=True)

    execute("image_undistorter", "--image_path", source, "--input_path", model, "--output_path", out)
    execute("patch_match_stereo", "--workspace_path", out, "--PatchMatchStereo.geom_consistency", "1")
    execute("stereo_fusion", "--workspace_path", out, "--input_type", "geometric", "--output_path", out / "fused.ply")
    execute("poisson_mesher", "--input_path", out / "fused.ply", "--output_path", out / "mesh.ply")
    return {"bytes": (out / "mesh.ply").stat().st_size}

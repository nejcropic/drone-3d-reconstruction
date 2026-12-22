"""Dense depth on the CPU: rectified stereo pairs of a COLMAP model, checked across views.

An orbit moves mostly sideways, so neighbouring images are nearly rectified already. This replaces
CUDA PatchMatch when no such GPU is available; it needs visible texture on the object.
"""

from concurrent.futures import ThreadPoolExecutor
from pathlib import Path

import cv2
import numpy as np

from scripts.reconstruction.surface_fusion import View, fuse, metric_views, to_colmap

PAIR_ANGLE_DEG = (3.0, 20.0)  # viewing angle between the images of one pair
BEST_ANGLE_DEG = 8.0
PARTNERS = 3
# COLMAP puts the centre of the first pixel at (0.5, 0.5), OpenCV at (0, 0).
HALF_PIXEL = np.array([[0, 0, 0.5], [0, 0, 0.5], [0, 0, 0]])
MAX_DEPTH_DISAGREEMENT = 0.01  # relative, between two views of one surface point


def undistorted_views(source, model):
    """Pinhole views and a loader for the corresponding undistorted images."""
    import pycolmap

    scene = pycolmap.Reconstruction(model)
    cameras = {}
    for index, camera in scene.cameras.items():
        # calibration_matrix holds the pinhole part; the remaining parameters are the distortion.
        p = list(map(float, camera.params))
        k1, k2, p1, p2 = {"SIMPLE_RADIAL": lambda: (p[3], 0, 0, 0), "OPENCV": lambda: p[4:8]}[camera.model_name]()
        cameras[index] = np.asarray(camera.calibration_matrix()) - HALF_PIXEL, np.array([k1, k2, p1, p2]), (camera.width, camera.height)
    views, distortion = [], {}
    for image in sorted((i for i in scene.images.values() if i.has_pose), key=lambda i: i.name):
        pose = image.cam_from_world().matrix()
        k, d, size = cameras[image.camera_id]
        views.append(View(image.name, k, pose[:, :3], pose[:, 3], size))
        distortion[image.name] = d

    def load(view):
        image = cv2.imread(str(Path(source) / view.name))
        if image is None:
            raise ValueError(f"Unreadable image {view.name}")
        return cv2.undistort(image, view.k, distortion[view.name])

    return views, load


def partners(view, views, target):
    """Neighbours with a sideways baseline and a useful viewing angle to the object."""
    ray = view.center - target
    found = []
    for other in views:
        if other is view:
            continue
        side = other.center - target
        angle = np.degrees(np.arccos(np.clip(ray @ side / np.linalg.norm(ray) / np.linalg.norm(side), -1, 1)))
        baseline = view.rotation @ (other.center - view.center)
        if (PAIR_ANGLE_DEG[0] <= angle <= PAIR_ANGLE_DEG[1]
                and abs(baseline[0]) > 2 * max(abs(baseline[1]), abs(baseline[2]))):
            found.append((abs(angle - BEST_ANGLE_DEG), other.name, other))
    return [other for *_, other in sorted(found, key=lambda f: f[:2])[:PARTNERS]]


def pair_depth(view, other, first, second, bounds):
    """Depth image of view from one rectified pair; 0 where the match is missing or inconsistent.

    Only the part of the rectified images around the box is computed.
    """
    baseline = other.center - view.center
    x = baseline * np.sign(view.rotation[0] @ baseline)  # keep the images upright
    x = x / np.linalg.norm(x)
    y = np.cross(view.rotation[2], x)
    y /= np.linalg.norm(y)
    rectified = np.stack((x, y, np.cross(x, y)))
    focal = float(view.k[0, 0])
    corners = np.array(np.meshgrid(*np.reshape(bounds, (2, 3)).T)).reshape(3, -1).T
    projected = [(corners - v.center) @ rectified.T for v in (view, other)]
    if min(p[:, 2].min() for p in projected) <= 0.05:
        return None  # the camera is inside or next to the box
    near, far = projected[0][:, 2].min(), projected[0][:, 2].max()
    boxes = [focal * p[:, :2] / p[:, 2:] for p in projected]
    offsets = [b[:, 0].min() for b in boxes]
    top = min(b[:, 1].min() for b in boxes)
    product = focal * float(rectified[0] @ baseline)  # positive when other lies to the right
    ends = np.array([product / near, product / far]) - offsets[0] + offsets[1]
    low = int(np.floor(ends.min())) - 2
    count = int(np.ceil((ends.max() + 2 - low) / 16)) * 16
    margin = count + abs(low) + 8
    width = int(max(np.ptp(b[:, 0]) for b in boxes)) + 2 * margin
    height = int(max(b[:, 1].max() for b in boxes) - top) + 2 * 8
    if width * height > 4 * view.size[0] * view.size[1]:
        return None
    ks = [np.array([[focal, 0, margin - o], [0, focal, 8 - top], [0, 0, 1]]) for o in offsets]
    a, b = (cv2.warpPerspective(image, k @ rectified @ v.rotation.T @ np.linalg.inv(v.k), (width, height))
            for image, k, v in zip((first, second), ks, (view, other)))
    block = 5

    def match(left, right, minimum):
        return cv2.StereoSGBM_create(minimum, count, block, 8 * block ** 2, 32 * block ** 2, 1, 31, 10, 100, 2,
                                     cv2.STEREO_SGBM_MODE_SGBM_3WAY).compute(left, right).astype(np.float32) / 16

    left = match(a, b, low)
    # Match right to left on mirrored images; both directions must agree.
    right = match(np.ascontiguousarray(b[:, ::-1]), np.ascontiguousarray(a[:, ::-1]), low)[:, ::-1]
    target = np.rint(np.arange(width)[None] - left).astype(int)
    inside = (left >= low) & (target >= 0) & (target < width)
    back = np.take_along_axis(right, np.clip(target, 0, width - 1), axis=1)
    v, u = np.nonzero(inside & (np.abs(back - left) <= 1.5) & (a.max(axis=2) > 0))
    # Rectified pixel -> point -> depth along the axis of the original camera.
    z = product / (left[v, u] - ks[0][0, 2] + ks[1][0, 2])
    points = np.column_stack(((u - ks[0][0, 2]) / focal * z, (v - ks[0][1, 2]) / focal * z, z))
    depth = np.zeros((height, width), np.float32)
    depth[v, u] = points @ (view.rotation @ rectified.T)[2]
    depth[(depth < 0.9 * near) | (depth > 1.1 * far)] = 0
    back = ks[0] @ rectified @ view.rotation.T @ np.linalg.inv(view.k)
    return cv2.warpPerspective(depth, back, view.size, flags=cv2.INTER_NEAREST | cv2.WARP_INVERSE_MAP)


def consistent(view, depths, others):
    """Keep pixels whose surface point appears at the same depth in at least one other view."""
    depth = depths[view.name]
    v, u = np.nonzero(depth)
    z = depth[v, u]
    points = np.column_stack(((u - view.k[0, 2]) / view.k[0, 0] * z, (v - view.k[1, 2]) / view.k[1, 1] * z, z))
    world = (points - view.translation) @ view.rotation
    agreements = np.zeros(len(world), int)
    for other in others:
        camera = world @ other.rotation.T + other.translation
        with np.errstate(divide="ignore", invalid="ignore"):
            x = np.rint(other.k[0, 0] * camera[:, 0] / camera[:, 2] + other.k[0, 2])
            y = np.rint(other.k[1, 1] * camera[:, 1] / camera[:, 2] + other.k[1, 2])
        ok = (camera[:, 2] > 0) & (x >= 0) & (x < other.size[0]) & (y >= 0) & (y < other.size[1])
        seen = np.zeros(len(world))
        seen[ok] = depths[other.name][y[ok].astype(int), x[ok].astype(int)]
        agreements += np.abs(seen - camera[:, 2]) <= MAX_DEPTH_DISAGREEMENT * camera[:, 2]
    kept = np.zeros_like(depth)
    good = agreements >= 1
    kept[v[good], u[good]] = z[good]
    return kept


def dense(source, model, out, alignment, bounds):
    """Write out/mesh.ply in COLMAP coordinates, like the external COLMAP path."""
    import trimesh

    raw, load = undistorted_views(source, model)
    views = metric_views(raw, alignment)
    target = np.reshape(np.asarray(bounds, dtype=float), (2, 3)).mean(axis=0)
    images = {v.name: load(v) for v in raw}

    def estimate(view):
        maps = [d for other in partners(view, views, target)
                if (d := pair_depth(view, other, images[view.name], images[other.name], bounds)) is not None]
        if not maps:
            return view.name, np.zeros(view.size[::-1], np.float32)
        values = np.stack([m.ravel() for m in maps])
        pixels = np.flatnonzero(values.max(axis=0))
        values = np.sort(np.where(values[:, pixels] > 0, values[:, pixels], np.inf), axis=0)
        count = np.isfinite(values).sum(axis=0)
        columns = np.arange(len(pixels))
        middle, largest = values[(count - 1) // 2, columns], values[count - 1, columns]
        agreed = largest - values[0] <= MAX_DEPTH_DISAGREEMENT * middle
        depth = np.zeros(maps[0].size, np.float32)
        depth[pixels[agreed]] = middle[agreed]
        return view.name, depth.reshape(maps[0].shape)

    with ThreadPoolExecutor(4) as pool:
        depths = dict(pool.map(estimate, views))
        order = sorted(views, key=lambda v: v.name)
        near_views = {v.name: sorted((o for o in order if o is not v),
                                     key=lambda o: np.linalg.norm(o.center - v.center))[:8] for v in views}
        checked = dict(pool.map(lambda v: (v.name, consistent(v, depths, near_views[v.name])), views))
    coverage = float(np.mean([np.mean(d > 0) for d in checked.values()]))
    vertices, faces, info = fuse(views, lambda v: checked[v.name], bounds)
    trimesh.Trimesh(to_colmap(vertices, alignment), faces, process=False).export(out / "mesh.ply")
    return {"method": "stereo", "valid_depth_fraction": coverage, **info}

"""Fuse depth maps of posed images into one triangle mesh inside a metric box (truncated signed distance)."""

from concurrent.futures import ThreadPoolExecutor
from dataclasses import dataclass

import numpy as np

TRUNCATION_VOXELS = 4
MIN_VIEWS = 2
GRID = 192  # cells along the longest side of the box
CHUNK = 200_000  # voxels per task, small enough for the CPU cache


@dataclass(frozen=True)
class View:
    """Pinhole camera without distortion. rotation and translation map world to camera (OpenCV axes)."""

    name: str
    k: np.ndarray
    rotation: np.ndarray
    translation: np.ndarray
    size: tuple  # width, height

    @property
    def center(self):
        return -self.rotation.T @ self.translation


def metric_views(views, alignment):
    """COLMAP cameras in the metric Z-up frame of the MuJoCo export."""
    s = alignment["scale_m"]
    r = np.asarray(alignment["mujoco_from_optitrack"]) @ np.asarray(alignment["rotation"])
    b = np.asarray(alignment["mujoco_from_optitrack"]) @ np.asarray(alignment["translation_m"])
    return [View(v.name, v.k, v.rotation @ r.T, s * v.translation - v.rotation @ r.T @ b, v.size) for v in views]


def to_colmap(vertices, alignment):
    """Inverse of the export transform: metric Z-up vertices back to COLMAP coordinates."""
    z_up = np.asarray(alignment["mujoco_from_optitrack"])
    r = np.asarray(alignment["rotation"])
    return ((vertices @ z_up) - np.asarray(alignment["translation_m"])) @ r / alignment["scale_m"]


def fuse(views, depth_of, bounds, *, grid=GRID, min_views=MIN_VIEWS):
    """Average signed distances of all depth maps. depth_of(view) is a metric depth image, 0 = unknown."""
    from skimage.measure import marching_cubes

    low, high = np.reshape(np.asarray(bounds, dtype=float), (2, 3))
    voxel = float((high - low).max() / grid)
    shape = np.maximum(2, np.ceil((high - low) / voxel).astype(int) + 1)
    axes = [low[i] + voxel * np.arange(shape[i]) for i in range(3)]
    points = np.stack(np.meshgrid(*axes, indexing="ij"), axis=-1).reshape(-1, 3).astype(np.float32)
    total, weight = np.zeros(len(points), np.float32), np.zeros(len(points), np.uint16)
    hidden = np.zeros(len(points), np.uint16)  # views that measured a surface in front
    truncation = TRUNCATION_VOXELS * voxel
    chunks = [slice(i, i + CHUNK) for i in range(0, len(points), CHUNK)]

    def integrate(chunk, view, depth):
        camera = points[chunk] @ view.rotation.T.astype(np.float32) + view.translation.astype(np.float32)
        z = camera[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = np.rint(np.float32(view.k[0, 0]) * camera[:, 0] / z + np.float32(view.k[0, 2]))
            v = np.rint(np.float32(view.k[1, 1]) * camera[:, 1] / z + np.float32(view.k[1, 2]))
        width, height = view.size
        index = np.flatnonzero((z > 0) & (u >= 0) & (u < width) & (v >= 0) & (v < height))
        measured = depth[v[index].astype(np.int32), u[index].astype(np.int32)]
        distance = measured - z[index]
        known = (measured > 0) & (distance > -truncation)
        hidden[chunk][index[(measured > 0) & ~known]] += 1
        index = index[known]
        total[chunk][index] += np.minimum(1.0, distance[known] / truncation)
        weight[chunk][index] += 1

    with ThreadPoolExecutor() as pool:
        for view in views:
            depth = depth_of(view)
            if depth is not None:
                list(pool.map(lambda chunk: integrate(chunk, view, depth), chunks))
    # Volume that is only ever hidden counts as solid, which closes the surface like space carving.
    # One noisy depth map must not create solid volume, nor override a view that saw free space.
    observed = weight >= min_views
    field = np.where(observed, total / np.maximum(weight, 1), np.where((hidden >= min_views) & (total <= 0), -1.0, np.nan)).reshape(shape)
    if not observed.any() or not np.nanmin(field) < 0 < np.nanmax(field):
        raise ValueError("No surface inside the bounds. Check the metric bounds and the depth maps.")
    # NaN corners drop their cells: nothing is known there.
    known = ~np.isnan(field)
    cells = np.ones(tuple(n - 1 for n in shape), bool)
    for corner in np.ndindex(2, 2, 2):
        cells &= known[tuple(slice(c, n - 1 + c) for c, n in zip(corner, shape))]
    mask = np.zeros(shape, bool)
    mask[1:, 1:, 1:] = cells  # skimage tests the far corner of a cell
    vertices, faces, _, _ = marching_cubes(np.nan_to_num(field, nan=1.0), 0.0, spacing=(voxel,) * 3, mask=mask)
    # skimage orients faces towards higher values, which is free space here.
    return vertices + low, faces, {"voxel_m": voxel, "views": len(views), "faces": len(faces)}

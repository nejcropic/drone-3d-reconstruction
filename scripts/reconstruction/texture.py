"""Bake photographs of a COLMAP model onto a metric mesh as one texture image."""

import cv2
import numpy as np

TEXTURE_PX = 1024
OCCLUSION_M = 0.004
MIN_COSINE = 0.2  # grazing views smear the texture
SHARPNESS = 6  # exponent of the view weight; high values favour the most frontal photograph


def unwrap(mesh):
    """Duplicate vertices along chart borders and return vertices, faces and UV in [0, 1]."""
    import xatlas

    mapping, faces, uv = xatlas.parametrize(np.asarray(mesh.vertices, np.float32), np.asarray(mesh.faces, np.uint32),
                                            np.asarray(mesh.vertex_normals, np.float32))
    return np.asarray(mesh.vertices)[mapping], faces.astype(int), uv


def texels(vertices, faces, uv, size):
    """Pixel row and column, surface point and normal for every texel covered by a triangle."""
    rows, columns, points, normals = [], [], [], []
    corners = np.column_stack((uv[:, 0] * size, (1 - uv[:, 1]) * size)) - 0.5  # image row 0 is v = 1
    for face in faces:
        a, b, c = corners[face]
        area = (b[0] - a[0]) * (c[1] - a[1]) - (b[1] - a[1]) * (c[0] - a[0])
        normal = np.cross(vertices[face[1]] - vertices[face[0]], vertices[face[2]] - vertices[face[0]])
        length = np.linalg.norm(normal)
        if abs(area) < 1e-9 or length == 0:
            continue
        low = np.maximum(np.floor(np.min((a, b, c), axis=0)).astype(int), 0)
        high = np.minimum(np.ceil(np.max((a, b, c), axis=0)).astype(int), size - 1)
        x, y = np.meshgrid(np.arange(low[0], high[0] + 1), np.arange(low[1], high[1] + 1))
        w1 = ((x - a[0]) * (c[1] - a[1]) - (y - a[1]) * (c[0] - a[0])) / area
        w2 = ((b[0] - a[0]) * (y - a[1]) - (b[1] - a[1]) * (x - a[0])) / area
        inside = (w1 >= 0) & (w2 >= 0) & (w1 + w2 <= 1)
        w1, w2 = w1[inside, None], w2[inside, None]
        rows.append(y[inside])
        columns.append(x[inside])
        points.append((1 - w1 - w2) * vertices[face[0]] + w1 * vertices[face[1]] + w2 * vertices[face[2]])
        normals.append(np.broadcast_to(normal / length, (len(w1), 3)))
    return np.concatenate(rows), np.concatenate(columns), np.concatenate(points), np.concatenate(normals)


def bake(mesh, source, model, alignment, path, *, size=TEXTURE_PX):
    """Write path and return (vertices, faces, uv, info). Texels no camera saw take the nearest colour."""
    from scripts.reconstruction.stereo_dense import undistorted_views
    from scripts.reconstruction.surface_fusion import metric_views

    raw, load = undistorted_views(source, model)
    vertices, faces, uv = unwrap(mesh)
    rows, columns, points, normals = texels(vertices, faces, uv, size)
    color, total = np.zeros((len(points), 3)), np.zeros(len(points))
    for view, original in zip(metric_views(raw, alignment), raw):
        camera = points @ view.rotation.T + view.translation
        z = camera[:, 2]
        with np.errstate(divide="ignore", invalid="ignore"):
            u = view.k[0, 0] * camera[:, 0] / z + view.k[0, 2]
            v = view.k[1, 1] * camera[:, 1] / z + view.k[1, 2]
        index = np.flatnonzero((z > 0) & (u >= 0) & (u < view.size[0] - 1) & (v >= 0) & (v < view.size[1] - 1))
        if not len(index):
            continue
        # The texels themselves are the depth buffer; they are denser than half-resolution pixels.
        cell = (v[index] // 4).astype(int) * view.size[0] + (u[index] // 4).astype(int)
        nearest = np.full(cell.max() + 1, np.inf)
        np.minimum.at(nearest, cell, z[index])
        ray = view.center - points[index]
        cosine = np.einsum("ij,ij->i", ray, normals[index]) / np.linalg.norm(ray, axis=1)
        # A 4 px cell spans more depth on an oblique surface.
        slack = OCCLUSION_M + 4 * z[index] / view.k[0, 0] / np.maximum(cosine, MIN_COSINE)
        good = (cosine > MIN_COSINE) & (z[index] < nearest[cell] + slack)
        index, weight = index[good], cosine[good] ** SHARPNESS
        x, y = (c[index].astype(np.float32) for c in (u, v))
        padding = -len(x) % size  # remap refuses more than 32767 rows
        maps = [np.pad(c, (0, padding)).reshape(-1, size) for c in (x, y)]
        sampled = cv2.remap(load(original), *maps, cv2.INTER_LINEAR).reshape(-1, 3)[: len(x)]
        color[index] += weight[:, None] * sampled
        total[index] += weight
    seen = total > 0
    if not seen.any():
        raise ValueError("No photograph sees the mesh. Check the alignment and the bounds.")
    image = np.zeros((size, size, 3), np.uint8)
    empty = np.ones((size, size), np.uint8)
    image[rows[seen], columns[seen]] = color[seen] / total[seen, None]
    empty[rows[seen], columns[seen]] = 0
    # Extend colours past chart borders, otherwise filtering shows seams.
    _, labels = cv2.distanceTransformWithLabels(empty, cv2.DIST_L2, 5, labelType=cv2.DIST_LABEL_PIXEL)
    palette = np.zeros((labels.max() + 1, 3), np.uint8)
    palette[labels[empty == 0]] = image[empty == 0]
    if not cv2.imwrite(str(path), palette[labels]):
        raise OSError(f"Cannot write {path}")
    return vertices, faces, uv, {"texture_px": size, "photographed_fraction": float(seen.mean())}

"""SIFT/RANSAC image registration and point-transform operations."""

import cv2
import numpy as np

MATCH_WIDTH = 960


def align_images(reference_bgr, moving_bgr, *, match_width: int = MATCH_WIDTH):
    """Return a homography mapping original moving-image pixels to reference pixels."""
    if match_width < 64:
        raise ValueError("match_width mora biti vsaj 64 pikslov.")

    def features(image):
        scale = min(1.0, match_width / image.shape[1])
        small = cv2.resize(image, None, fx=scale, fy=scale, interpolation=cv2.INTER_AREA)
        points, descriptors = cv2.SIFT_create(nfeatures=2500).detectAndCompute(
            cv2.cvtColor(small, cv2.COLOR_BGR2GRAY), None)
        return scale, points, descriptors

    scale_reference, points_reference, desc_reference = features(reference_bgr)
    scale_moving, points_moving, desc_moving = features(moving_bgr)
    if desc_reference is None or desc_moving is None:
        raise ValueError("Premalo značilnic za poravnavo. Izberi drug par slik ali bolj teksturiran motiv.")
    pairs = cv2.BFMatcher().knnMatch(desc_moving, desc_reference, k=2)
    matches = [pair[0] for pair in pairs if len(pair) == 2 and pair[0].distance < 0.7 * pair[1].distance]
    if len(matches) < 12:
        raise ValueError("Premalo skladnih značilnic. Izberi drug par istega statičnega motiva.")
    source = np.float32([points_moving[m.queryIdx].pt for m in matches])
    destination = np.float32([points_reference[m.trainIdx].pt for m in matches])
    transform, mask = cv2.findHomography(source, destination, cv2.RANSAC, 3)
    inliers = int(mask.sum()) if mask is not None else 0
    if transform is None or inliers < 10 or inliers / len(matches) < 0.35:
        raise ValueError("Poravnava ni dovolj zanesljiva. Preglej overview.png in izberi drug par.")
    transform = (np.diag([1 / scale_reference, 1 / scale_reference, 1]) @ transform
                 @ np.diag([scale_moving, scale_moving, 1]))
    if not np.isfinite(transform).all() or abs(np.linalg.det(transform)) < 1e-8:
        raise ValueError("Neveljavna geometrija poravnave; rezultatov ne primerjaj.")
    return transform, {"matches": len(matches), "inliers": inliers,
                       "moving_B_to_reference_A": transform.tolist()}


def transform_points(points, homography):
    """Apply a 3x3 perspective transform to an Nx2 array of pixel coordinates."""
    points = np.asarray(points, dtype=np.float64)
    matrix = np.asarray(homography, dtype=np.float64)
    if points.ndim != 2 or points.shape[1] != 2 or matrix.shape != (3, 3):
        raise ValueError("Pričakujem točke Nx2 in matriko homografije 3x3.")
    homogeneous = np.column_stack((points, np.ones(len(points)))) @ matrix.T
    if np.any(np.isclose(homogeneous[:, 2], 0)):
        raise ValueError("Transformirana točka leži v neskončnosti.")
    return homogeneous[:, :2] / homogeneous[:, 2, None]

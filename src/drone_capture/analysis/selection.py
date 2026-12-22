"""Explainable selection of reconstruction images from a recorded orbit.

Each recorded frame gets exactly one decision. Thresholds are relative to neighbouring
views where the scene content matters: absolute sharpness changes with the visible side
of the object, blur of one frame against its neighbours does not.
"""

from dataclasses import dataclass, replace
import math

import cv2
import numpy as np

SELECTED = "selected"
# Nominal focal length of the 960 px wide Tello video, used only to place the object region.
NOMINAL_FOCAL_RATIO = 0.96
MIN_VIEWS = 24
MIN_STEP_DEG = 0.7  # finer steps only add near duplicates
CLIPPED_MARGIN = 0.15  # above the median of the session


@dataclass(frozen=True)
class SelectionSettings:
    view_step_deg: float = 5.0       # one image per azimuth step
    level_step_m: float = 0.10       # and per height level
    min_relative_sharpness: float = 0.5
    max_clipped_fraction: float = 0.35
    max_frozen_rows: float = 0.6     # plain walls and carpet in the recorded flights reach 0.44
    min_features_per_mpx: float = 200.0
    neighbour_views: int = 3         # sharpness is judged against this many steps to each side


def object_region(shape, *, bearing_error_deg=0.0, distance_m=None, radius_m=None, focal_px=None):
    """Column range of the object, or None when it leaves the image. Rows stay complete.

    bearing_error_deg is the object bearing to the right of the nose. The camera looks along
    the nose within a few degrees, which is enough for a region with a 1.5x margin.
    """
    height, width = shape[:2]
    focal = focal_px or NOMINAL_FOCAL_RATIO * width
    if abs(bearing_error_deg) >= 60:
        return None
    centre = width / 2 + focal * math.tan(math.radians(bearing_error_deg))
    half = width / 4 if not distance_m or not radius_m else 1.5 * focal * radius_m / max(distance_m, radius_m)
    if not 0 < centre < width:
        return None
    return max(0, int(centre - half)), min(width, int(centre + half))


def frame_quality(gray, region=None):
    """Exposure-independent sharpness, clipping, decoder smear and corner count of the object region."""
    left, right = region or (0, gray.shape[1])
    roi = gray[:, left:right]
    values = roi.astype(np.float32)
    contrast = float(values.var())
    laplacian = float(cv2.Laplacian(roi, cv2.CV_32F).var())
    rows = np.abs(np.diff(gray.astype(np.int16), axis=0)).mean(axis=1)
    corners = cv2.goodFeaturesToTrack(roi, 500, 0.01, 7)
    return {
        "sharpness": laplacian,
        "relative_contrast_sharpness": laplacian / (contrast + 25.0),
        "clipped_fraction": float(np.mean((roi <= 4) | (roi >= 251))),
        # A lost H.264 slice repeats one row down the rest of the image.
        "frozen_rows": float(np.mean(rows < 0.15)),
        "features_per_mpx": 0.0 if corners is None else 1e6 * len(corners) / roi.size,
    }


def _exposure_limit(items, settings):
    """A white or black object clips in every image; only images well above the session are badly exposed."""
    clipped = [i["clipped_fraction"] for i in items if not i.get("rejected") and i.get("object_in_view") is not False]
    return max(settings.max_clipped_fraction, float(np.median(clipped)) + CLIPPED_MARGIN) if clipped else 1.0


def _reject(item, settings, max_clipped):
    if item.get("rejected"):
        return item["rejected"]
    if item.get("object_in_view") is False:
        return "object_out_of_view"
    if item["frozen_rows"] > settings.max_frozen_rows:
        return "corrupted"
    if item["clipped_fraction"] > max_clipped:
        return "bad_exposure"
    if item["features_per_mpx"] < settings.min_features_per_mpx:
        return "too_few_features"
    return None


def select_views(items, settings=SelectionSettings()):
    """Fill 'decision' in every item and return (selected items in input order, settings used).

    Items carry frame_quality() values plus angle_deg and height_m, or None without a pose.
    An item rejected before scoring carries the reason in 'rejected'. A flight that covers few
    steps is resampled with finer ones: SfM of a short arc needs enough overlapping images, and
    an interrupted flight is still worth reconstructing.
    """
    while True:
        selected = _select_views(items, settings)
        if len(selected) >= MIN_VIEWS or settings.view_step_deg <= MIN_STEP_DEG:
            return selected, settings
        settings = replace(settings, view_step_deg=settings.view_step_deg / 2,
                           level_step_m=settings.level_step_m / 2, neighbour_views=settings.neighbour_views * 2)


def _select_views(items, settings):
    usable = []
    max_clipped = _exposure_limit(items, settings)
    for item in items:
        item["decision"] = _reject(item, settings, max_clipped)
        if item["decision"] is None:
            usable.append(item)
    posed = [i for i in usable if i["angle_deg"] is not None]
    unposed = [i for i in usable if i["angle_deg"] is None]
    lowest = min((i["height_m"] for i in posed), default=0.0)
    bins = {}
    for item in posed:
        view = int(item["angle_deg"] % 360 / settings.view_step_deg)
        level = round((item["height_m"] - lowest) / settings.level_step_m)
        bins.setdefault((level, view), []).append(item)
    count = math.ceil(360 / settings.view_step_deg)
    best = {}
    for (level, view), group in bins.items():
        nearby = [i["relative_contrast_sharpness"] for step in range(-settings.neighbour_views, settings.neighbour_views + 1)
                  for i in bins.get((level, (view + step) % count), ())]
        # Upper quartile: a mostly blurred neighbourhood must not define blur as normal.
        limit = settings.min_relative_sharpness * float(np.percentile(nearby, 75))
        for item in group:
            item["decision"] = "blurred" if item["relative_contrast_sharpness"] < limit else "redundant_view"
        sharp = [i for i in group if i["decision"] != "blurred"]
        if sharp:
            chosen = max(sharp, key=lambda i: i["relative_contrast_sharpness"] * min(1.0, i["features_per_mpx"] / 1000))
            chosen["decision"] = SELECTED
            best[level, view] = chosen
    # Images at a shared bin edge would be near duplicates; keep the sharper one.
    for (level, view), item in sorted(best.items()):
        other = best.get((level, (view + 1) % count))
        if other is None or other is item or not item["decision"] == other["decision"] == SELECTED:
            continue
        gap = abs((other["angle_deg"] - item["angle_deg"] + 180) % 360 - 180)
        if gap < 0.3 * settings.view_step_deg:
            worse = min(item, other, key=lambda i: i["relative_contrast_sharpness"])
            worse["decision"] = "redundant_view"
    if unposed:
        # Without poses only time order remains. Keep one sharpest image per time block.
        for block in np.array_split(np.arange(len(unposed)), min(len(unposed), 36)):
            group = [unposed[k] for k in block]
            for item in group:
                item["decision"] = "redundant_view"
            max(group, key=lambda i: i["relative_contrast_sharpness"])["decision"] = SELECTED
    return [item for item in items if item["decision"] == SELECTED]


def select_interval(items, count):
    """Baseline strategy: evenly spaced readable frames, without judging their content."""
    for item in items:
        item["decision"] = item.get("rejected") or "not_on_interval"
    readable = [item for item in items if not item.get("rejected")]
    for k in np.unique(np.linspace(0, len(readable) - 1, min(count, len(readable))).round().astype(int)):
        readable[k]["decision"] = SELECTED
    return [item for item in items if item["decision"] == SELECTED]


def missing_views(items, heights, settings=SelectionSettings()):
    """Azimuth gaps at the planned heights that a repeat flight should cover, with the reasons seen there.

    heights maps the height in the flight plan to its Y in the recorded poses.
    """
    count = math.ceil(360 / settings.view_step_deg)
    gaps = []
    for planned, height in heights.items():
        views = {}
        for item in items:
            if item.get("angle_deg") is not None and abs(item["height_m"] - height) <= settings.level_step_m:
                views.setdefault(int(item["angle_deg"] % 360 / settings.view_step_deg), []).append(item)
        have = {v for v, group in views.items() if any(i["decision"] == SELECTED for i in group)}
        runs = []
        for view in (v for v in range(count) if v not in have):
            if runs and runs[-1][-1] == view - 1:
                runs[-1].append(view)
            else:
                runs.append([view])
        if len(runs) > 1 and runs[0][0] == 0 and runs[-1][-1] == count - 1:
            runs[0] = runs.pop() + runs[0]  # One gap across azimuth zero.
        for run in runs:
            reasons = sorted({i["decision"] for v in run for i in views.get(v, ())} - {"redundant_view"})
            # A gap of one view between recorded neighbours is no reason to fly again.
            if len(run) > 1 or reasons:
                gaps.append({"height_y_m": planned, "start_deg": run[0] * settings.view_step_deg,
                             "span_deg": len(run) * settings.view_step_deg, "reasons": reasons or ["not_recorded"]})
    return gaps

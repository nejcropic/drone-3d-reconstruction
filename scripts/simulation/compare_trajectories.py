"""Compare capture paths before a flight: time, smoothness, clearance and coverage of the object.

Pure geometry with the measured camera model. No aircraft dynamics, no hardware. Heights share the
origin of height_y_m in config.yaml.
"""

import argparse
import json
import math
from pathlib import Path

import numpy as np

from drone_capture.config import _read_config
from drone_capture.flight.orbit_path import (CAMERA_TILT_DEG, HALF_VERTICAL_FOV_DEG, ring_waypoints, visible_band_m)
from drone_capture.trajectory import TimedTrajectory, plan_capture_trajectory

RATE_HZ = 20
HALF_HORIZONTAL_FOV_DEG = 27.5  # focal length 0.96 of the image width
MAX_INCIDENCE_DEG = 70.0
VIEW_STEP_DEG = 5.0  # spacing of the improved image selection
MIN_VIEWS = 3
MIN_TRIANGULATION_DEG = 5.0


def candidates(o, spread_m):
    """Paths of the same orbit configuration: one circle, two stacked circles and a vertical zigzag."""
    height, ring = o["height_y_m"], {k: v for k, v in o.items() if k != "heights_y_m"}
    levels = (height - spread_m, height + spread_m)
    limits = {"speed_m_s": o["speed_m_s"], "yaw_rate_deg_s": o["yaw_rate_deg_s"], "ramp_seconds": 1.0}
    zigzag = plan_capture_trajectory(pattern="vertical_zigzag", center_xz_m=tuple(o["center_xz_m"]),
                                     radius_m=o["radius_m"], heights_y_m=levels, view_count=240)
    return {
        "circle": TimedTrajectory(ring_waypoints(ring, 0.0), **limits),
        "stacked_circles": TimedTrajectory(ring_waypoints(ring | {"heights_y_m": list(levels)}, 0.0), **limits),
        "vertical_zigzag": TimedTrajectory(zigzag, **limits),
    }


def surface(o, low, high):
    """Points and normals of the object cylinder: side wall and top."""
    radius, (cx, cz) = o["object_radius_m"], o["center_xz_m"]
    a, y = (v.ravel() for v in np.meshgrid(np.radians(np.arange(0, 360, 5)), np.linspace(low, high, 13)))
    wall = np.column_stack((np.cos(a), np.zeros_like(a), np.sin(a)))
    b, r = (v.ravel() for v in np.meshgrid(np.radians(np.arange(0, 360, 15)), radius * np.array([0.2, 0.5, 0.8])))
    top = np.column_stack((cx + r * np.cos(b), np.full_like(b, high), cz + r * np.sin(b)))
    points = np.vstack((np.column_stack((cx + radius * wall[:, 0], y, cz + radius * wall[:, 2])), top))
    return points, np.vstack((wall, np.tile([0.0, 1.0, 0.0], (len(top), 1))))


def visible(position, yaw_deg, points, normals):
    """Points inside the image and seen at a usable angle; the object is convex, so nothing else hides them."""
    yaw, tilt = math.radians(yaw_deg), math.radians(CAMERA_TILT_DEG)
    ahead = np.array([math.cos(yaw), 0, -math.sin(yaw)])
    axis = math.cos(tilt) * ahead - math.sin(tilt) * np.array([0, 1.0, 0])
    right = np.cross(ahead, [0, 1.0, 0])
    up = np.cross(right, axis)
    ray = points - position
    depth = ray @ axis
    inside = (depth > 0) & (np.abs(ray @ right) <= depth * math.tan(math.radians(HALF_HORIZONTAL_FOV_DEG))) \
        & (np.abs(ray @ up) <= depth * math.tan(math.radians(HALF_VERTICAL_FOV_DEG)))
    facing = -np.einsum("ij,ij->i", ray, normals) / np.linalg.norm(ray, axis=1)
    return inside & (facing >= math.cos(math.radians(MAX_INCIDENCE_DEG)))


def viewpoints(samples):
    """Samples spaced like the improved selection: a new view after 5 deg or 5 % of the distance in height."""
    chosen = [samples[0]]
    for sample in samples:
        turned = abs((sample.yaw_deg - chosen[-1].yaw_deg + 180) % 360 - 180)
        if turned >= VIEW_STEP_DEG or abs(sample.position[1] - chosen[-1].position[1]) >= 0.05:
            chosen.append(sample)
    return chosen


def evaluate(path, o, object_y):
    times = np.arange(0, path.duration, 1 / RATE_HZ)
    samples = [path.at(float(t)) for t in times]
    position = np.array([s.position for s in samples])
    velocity = np.array([s.velocity for s in samples])
    yaw_rate = np.array([s.yaw_rate_deg_s for s in samples])
    # Corners of a polyline are steps in velocity. The aircraft answers with a lag of about 1 s.
    window = RATE_HZ
    acceleration = np.linalg.norm(velocity[window:] - velocity[:-window], axis=1) if len(times) > window else np.zeros(1)
    radial = np.hypot(position[:, 0] - o["center_xz_m"][0], position[:, 2] - o["center_xz_m"][1])
    walls = [np.minimum(position[:, i] - o[f"{a}_bounds_m"][0], o[f"{a}_bounds_m"][1] - position[:, i]).min()
             for i, a in enumerate("xyz")]
    points, normals = surface(o, *object_y)
    views = viewpoints(samples)
    seen = np.array([visible(np.array(v.position), v.yaw_deg, points, normals) for v in views])
    directions = np.array([v.position for v in views])[:, None] - points[None]
    directions /= np.linalg.norm(directions, axis=2, keepdims=True)
    spread = np.zeros(len(points))
    elevation = np.zeros(len(points))
    for j in range(len(points)):
        rays = directions[seen[:, j], j]
        if len(rays) > 1:
            spread[j] = np.degrees(np.arccos(np.clip((rays @ rays.T).min(), -1, 1)))
            elevation[j] = np.ptp(np.degrees(np.arcsin(rays[:, 1])))
    count = seen.sum(axis=0)
    common = [np.sum(a & b) / max(1, min(a.sum(), b.sum())) for a, b in zip(seen, seen[1:])]
    seconds = path.duration
    # Takeoff, stabilization and approach take about 25 s of max_flight_seconds.
    return {
        "duration_s": seconds,
        "fits_flight_time": seconds + 25 < o["max_flight_seconds"],
        "battery_percent": seconds / 60 * o["battery_percent_per_minute"],
        "path_length_m": float(np.linalg.norm(np.diff(position, axis=0), axis=1).sum()),
        "max_velocity_change_m_s_per_s": float(acceleration.max()),
        "max_yaw_rate_deg_s": float(np.abs(yaw_rate).max()),
        "height_changes": int(np.sum(np.diff(np.sign(np.where(np.abs(velocity[:, 1]) > 1e-6, 1, 0))) > 0)),
        "min_object_clearance_m": float(radial.min() - o["object_radius_m"]),
        "min_distance_to_volume_m": float(min(walls)),
        "views": len(views),
        "covered_surface_fraction": float(np.mean((count >= MIN_VIEWS) & (spread >= MIN_TRIANGULATION_DEG))),
        "median_views_per_point": float(np.median(count)),
        "median_elevation_diversity_deg": float(np.median(elevation[count > 0])) if count.any() else 0.0,
        "median_adjacent_overlap": float(np.median(common)),
    }, position, views


def draw(paths, o, object_y, output):
    """Object, viewpoints, viewing directions, flight volume and clearance in one interactive page."""
    import plotly.graph_objects as go

    figure = go.Figure()
    angle = np.linspace(0, 2 * np.pi, 49)
    (cx, cz), radius = o["center_xz_m"], o["object_radius_m"]

    def cylinder(r, low, high, **style):
        a, y = np.meshgrid(angle, [low, high])
        figure.add_surface(x=cx + r * np.cos(a), y=y, z=cz + r * np.sin(a), showscale=False, showlegend=True,
                           hoverinfo="skip", **style)

    cylinder(radius, *object_y, name="Objekt", colorscale=[[0, "#8a6d3b"], [1, "#8a6d3b"]], opacity=0.9)
    cylinder(radius + o["clearance_m"], *o["y_bounds_m"], name="Varnostna razdalja", opacity=0.12,
             colorscale=[[0, "#c0392b"], [1, "#c0392b"]])
    bx, by, bz = (o[f"{a}_bounds_m"] for a in "xyz")
    loop = [(0, 0), (1, 0), (1, 1), (0, 1), (0, 0)]
    edges = [(bx[i], by[k], bz[j]) for k in (0, 1) for i, j in loop]
    for i, j in loop[1:4]:
        edges += [(None,) * 3, (bx[i], by[0], bz[j]), (bx[i], by[1], bz[j])]
    figure.add_scatter3d(**dict(zip("xyz", zip(*edges))), mode="lines", name="Dovoljeni prostor",
                         line={"color": "#6b7785", "width": 3}, hoverinfo="skip")
    for index, (name, (position, views)) in enumerate(paths.items()):
        color, shown = ("#0072b2", "#b64900", "#007a5a")[index % 3], True if index == 0 else "legendonly"
        figure.add_scatter3d(x=position[::10, 0], y=position[::10, 1], z=position[::10, 2], mode="lines", name=name,
                             legendgroup=name, visible=shown, line={"color": color, "width": 5})
        tilt = math.radians(CAMERA_TILT_DEG)
        rays = []
        for view in views:
            yaw = math.radians(view.yaw_deg)
            direction = (math.cos(tilt) * math.cos(yaw), -math.sin(tilt), -math.cos(tilt) * math.sin(yaw))
            rays += [view.position, tuple(p + 0.15 * d for p, d in zip(view.position, direction)), (None,) * 3]
        figure.add_scatter3d(**dict(zip("xyz", zip(*rays))), mode="lines+markers", name=f"{name}: pogledi",
                             legendgroup=name, visible=shown, line={"color": color, "width": 2},
                             marker={"size": 2, "color": color})
    figure.update_layout(title="Načrtovane poti zajema (geometrija, brez dinamike)", template="plotly_white",
                         scene={"xaxis_title": "Motive X (m)", "yaxis_title": "Višina Y (m)", "zaxis_title": "Motive Z (m)",
                                "aspectmode": "data", "camera": {"up": {"x": 0, "y": 1, "z": 0}}})
    figure.write_html(output, include_plotlyjs=True)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New folder")
    parser.add_argument("--config", type=Path, default=Path("config.yaml"))
    parser.add_argument("--height-spread-m", type=float, default=0.12, help="Both levels lie this far from height_y_m.")
    parser.add_argument("--object-y-m", type=float, nargs=2, metavar=("LOW", "HIGH"),
                        help="Object bottom and top. Default: the band visible from height_y_m.")
    args = parser.parse_args(argv)
    o = _read_config(args.config)["physical_orbit"]
    object_y = args.object_y_m or visible_band_m(o["height_y_m"], o["radius_m"])
    if not object_y[0] < object_y[1] or args.height_spread_m <= 0:
        parser.error("Expected LOW < HIGH and a positive height spread.")
    args.output.mkdir(parents=True, exist_ok=False)
    report, drawn = {}, {}
    for name, path in candidates(o, args.height_spread_m).items():
        report[name], position, views = evaluate(path, o, object_y)
        drawn[name] = position, views
    result = {"simulation": "geometry only, no dynamics", "object_y_m": list(object_y),
              "camera": {"tilt_deg": CAMERA_TILT_DEG, "half_fov_deg": [HALF_HORIZONTAL_FOV_DEG, HALF_VERTICAL_FOV_DEG]},
              "paths": report}
    (args.output / "trajectories.json").write_text(json.dumps(result, indent=2), encoding="utf-8")
    names = list(report)
    table = ["| Merilo | " + " | ".join(names) + " |", "|---" * (len(names) + 1) + "|"]
    for key in report[names[0]]:
        cells = [f"{v:.3g}" if isinstance(v := report[n][key], float) else str(v) for n in names]
        table.append(f"| {key} | " + " | ".join(cells) + " |")
    (args.output / "trajectories.md").write_text("\n".join(table) + "\n", encoding="utf-8")
    draw(drawn, o, object_y, args.output / "trajectories.html")
    print("\n".join(table))


if __name__ == "__main__":
    main()

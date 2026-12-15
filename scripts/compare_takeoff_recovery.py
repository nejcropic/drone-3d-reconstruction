"""Offline launch-relative reference and horizontal takeoff handoff study.

No hardware access. The existing model starts AFTER takeoff. Altitude is
reported separately: UD dynamics are uncalibrated and not simulated here.
"""

import argparse
import json
from dataclasses import asdict
from pathlib import Path

import numpy as np

from scripts.compare_hold_controllers import Controller, Initial, PLANTS, simulate


def launch_reference(ground_xyz, height_m):
    """OptiTrack Y-up: target above the original ground position, not hover."""
    ground = np.asarray(ground_xyz, dtype=float)
    if ground.shape != (3,) or not np.isfinite(ground).all() or not np.isfinite(height_m) or height_m <= 0:
        raise ValueError("Expected finite XYZ ground position and positive relative height.")
    return ground + np.array([0., height_m, 0.])


def handoff(ground_xyz, airborne_xyz, height_m):
    reference = launch_reference(ground_xyz, height_m)
    airborne = np.asarray(airborne_xyz, dtype=float)
    if airborne.shape != (3,) or not np.isfinite(airborne).all():
        raise ValueError("Expected finite airborne XYZ position.")
    offset = airborne - np.asarray(ground_xyz, dtype=float)
    return dict(reference_xyz_m=reference.tolist(), relative_height_m=float(offset[1]),
                horizontal_offset_m=float(np.hypot(offset[0], offset[2])),
                error_xyz_m=(reference - airborne).tolist(),
                existing_height_bound_ok=bool(0.35 < offset[1] < 1.50))


INITIALS = tuple(Initial(f"{axis}_{speed:+.2f}", offset, velocity)
                 for axis, offset in (("fb", (0.25, 0.)), ("lr", (0., 0.25)))
                 for speed in (0., 0.10, 0.21, -0.10)
                 for velocity in ((speed, 0.) if axis == "fb" else (0., speed),))
CONTROLLERS = (Controller("PD20_8", 20, 8), Controller("PD20_8_warm", 20, 8, warm=True))


def study():
    rows = []
    for plant in PLANTS:
        for initial in INITIALS:
            for controller in CONTROLLERS:
                for target in ("hold_airborne", "return_to_launch"):
                    r = simulate(plant, initial, controller,
                                 target_xz=(0., 0.) if target == "return_to_launch" else None,
                                 duration_s=12.)
                    # No success after crossing the existing abort-request radius.
                    r.update(target=target, reached_launch_region=bool(
                        target == "return_to_launch" and r["stable_at_end"] and
                        r["first_boundary_crossing_s"] is None))
                    rows.append(r)
    summaries = []
    for target in ("hold_airborne", "return_to_launch"):
        for controller in CONTROLLERS:
            group = [r for r in rows if r["target"] == target and r["controller"] == controller.name]
            summaries.append(dict(target=target, controller=controller.name, cases=len(group),
                                  boundary_crossings=sum(r["first_boundary_crossing_s"] is not None for r in group),
                                  stable_at_end=sum(r["stable_at_end"] for r in group),
                                  reached_launch_region=sum(r["reached_launch_region"] for r in group),
                                  median_final_target_error_m=float(np.median([r["final_error_m"] for r in group]))))
    return dict(flight_validated=False, horizon_s=12., plants=[asdict(p) for p in PLANTS],
                initials=[asdict(i) for i in INITIALS], controllers=[asdict(c) for c in CONTROLLERS],
                example=handoff((1., 0.9, 2.), (1.25, 1.2, 2.), 0.8),
                limitations=["Horizontal fixed-yaw model only; no takeoff, altitude or landing dynamics.",
                             "Warm case assumes exact initial velocity, not measured estimator performance.",
                             "The example height is outside the current experimental airborne bounds.",
                             "A simulated boundary crossing is an abort-request diagnostic, not stopping distance."],
                summaries=summaries, results=rows)


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    args = parser.parse_args(argv)
    report = study()
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
    print(json.dumps(report["summaries"], indent=2))


if __name__ == "__main__":
    main()

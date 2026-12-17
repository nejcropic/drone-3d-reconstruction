"""Offline sensitivity study of horizontal hold, not a flight controller.

The FB fit is from LAB_2026-12-15.md, not a new fit. LR, negative RC,
wind/disturbance and landing dynamics are unvalidated. No hardware imports.
"""

import argparse
import json
from dataclasses import asdict, dataclass
from pathlib import Path

import numpy as np

from drone_capture.flight.horizontal_hold_math import FIT_DELAY, FIT_GAIN, FIT_TAU

DT = 0.05  # host control period
SUBSTEPS = 5
HORIZON = 4.0
BOUNDARY = 0.5  # existing horizontal hold abort-request radius, NOT a safe stopping radius


@dataclass(frozen=True)
class Plant:
    name: str
    fb_gain: float = FIT_GAIN
    lr_gain: float = FIT_GAIN
    tau: float = FIT_TAU
    delay: float = FIT_DELAY
    coupling: float = 0.0
    drift: tuple = (0.0, 0.0)
    negative_scale: float = 1.0
    deadband: int = 0  # hypothetical: |RC| <= deadband has no effect


@dataclass(frozen=True)
class Initial:
    name: str
    offset: tuple
    velocity: tuple


@dataclass(frozen=True)
class Controller:
    name: str
    kp: float
    kd: float = 0.0
    ki: float = 0.0
    warm: bool = False
    cap: int = 4


# These are explicit sensitivity probes, not confidence intervals or measured LR parameters.
PLANTS = (
    Plant("fb_fit_isotropic_assumption"),
    Plant("slow_weak", fb_gain=0.0065, lr_gain=0.0032, tau=2.0, delay=0.45),
    Plant("fast_strong", fb_gain=0.0194, lr_gain=0.0194, tau=0.65, delay=0.15),
    Plant("cross_axis_drift", coupling=0.35, drift=(0.02691, -0.02)),
    Plant("weak_reverse", negative_scale=0.25, drift=(0.02691, 0.0)),
    Plant("weak_lr", lr_gain=0.0032, drift=(0.0, 0.03)),
)
# Speeds/offset norms come from the lab summary, but their relative directions
# are hypothetical. These are not replays of the four physical recordings.
INITIALS = (
    Initial("small_motion", (0.0, 0.0), (0.0, 0.02)),
    Initial("trial1_aligned", (-0.3972, 0.0), (-0.1020, 0.0037)),
    Initial("trial2_aligned", (0.0, -0.4301), (-0.0016, -0.0194)),
    Initial("trial3_aligned", (0.0, 0.1872), (0.0236, 0.2111)),
    Initial("trial3_transverse", (0.1872, 0.0), (0.0236, 0.2111)),
)
CONTROLLERS = (
    Controller("neutral", 0), Controller("P20", 20), Controller("P15", 15), Controller("P10", 10),
    Controller("PD20_8", 20, 8), Controller("PD15_8", 15, 8), Controller("PD10_8", 10, 8),
    Controller("PD20_4", 20, 4), Controller("PD15_4", 15, 4), Controller("PD10_4", 10, 4),
    Controller("PD20_8_warm", 20, 8, warm=True), Controller("PI15_2", 15, ki=2),
)


def command(error, velocity, integral, controller, cap=4):
    """Fixed yaw-zero world XZ -> FB/LR, matching the existing common scaling.

    Return FB, LR; conditional integration freezes both axes under saturation.
    PI is an offline comparison only. Quantization is Python round as in hold.
    """
    trial = integral + DT * error if controller.ki else integral
    raw = controller.kp * error - controller.kd * velocity + controller.ki * trial
    if controller.ki and np.max(np.abs(raw)) > cap:
        raw = controller.kp * error - controller.kd * velocity + controller.ki * integral
    else:
        integral = trial
    scale = max(1.0, np.max(np.abs(raw)) / cap)
    return np.array([round(float(x / scale)) for x in raw]), integral


def simulate(plant, initial, controller, *, target_xz=None, duration_s=HORIZON, initial_velocity_estimate=None):
    """Fixed-reference counterfactual over 4 s; does not model LAND or takeoff.

    The boundary crossing is measured, not enforced in this offline study.
    All post-crossing motion is hypothetical and cannot predict stopping distance.
    """
    dt = DT / SUBSTEPS
    p = np.array(initial.offset, dtype=float)
    reference = p.copy() if target_xz is None else np.asarray(target_xz, dtype=float)
    steps = round(duration_s / DT)
    if steps < 1 or not np.isclose(steps * DT, duration_s) or reference.shape != (2,) or not np.isfinite(reference).all():
        raise ValueError("Invalid simulation target or duration.")
    v = np.array(initial.velocity, dtype=float)
    estimated = v.copy() if controller.warm else np.zeros(2)
    if initial_velocity_estimate is not None:
        estimated = np.asarray(initial_velocity_estimate, dtype=float).copy()
        if estimated.shape != (2,) or not np.isfinite(estimated).all():
            raise ValueError("Invalid initial velocity estimate.")
    integral = np.zeros(2)
    previous = p.copy()
    drift = np.array(plant.drift)
    gain = np.array([[plant.fb_gain, plant.coupling * plant.lr_gain],
                     [-plant.coupling * plant.fb_gain, plant.lr_gain]])
    # Fractional delay rounded to nearest integration step (<=5 ms error).
    delay_steps = round(plant.delay / dt)
    history = [np.zeros(2) for _ in range(delay_steps)]
    positions, velocities, commands = [p.copy()], [v.copy()], []
    crossing = 0.0 if np.linalg.norm(p) >= BOUNDARY else None
    a = np.exp(-dt / plant.tau)
    for i in range(steps):
        if i:
            # Same backward difference / low-pass formula as the live Velocity class.
            estimated += (p - previous - DT * estimated) / (0.2 + DT)
        previous = p.copy()
        u, integral = command(reference - p, estimated, integral, controller, cap=controller.cap)
        commands.append(u)
        for j in range(SUBSTEPS):
            history.append(u)
            delayed = history.pop(0)
            effective = np.where(np.abs(delayed) <= plant.deadband, 0, delayed)
            effective = np.where(effective < 0, plant.negative_scale * effective, effective)
            target = gain @ effective + drift
            # Exact zero-order-hold integration of p'=v, v'=(target-v)/tau.
            p += target * dt + (v - target) * plant.tau * (1 - a)
            v = target + (v - target) * a
            if crossing is None and np.linalg.norm(p) >= BOUNDARY:
                crossing = (i * SUBSTEPS + j + 1) * dt
        positions.append(p.copy())
        velocities.append(v.copy())
    positions = np.array(positions)
    errors = np.linalg.norm(positions[1:] - reference, axis=1)
    radius = np.linalg.norm(positions, axis=1)
    speed = np.linalg.norm(velocities[1:], axis=1)
    # Diagnostic criterion only: continuous 1 s within 5 cm and 3 cm/s.
    stable = (errors <= 0.05) & (speed <= 0.03)
    run = 0
    settled = None
    for i, good in enumerate(stable):
        run = run + 1 if good else 0
        if run >= round(1 / DT):
            settled = (i + 1) * DT
            break
    return dict(plant=plant.name, initial=initial.name, controller=controller.name,
                initial_error_m=float(np.linalg.norm(positions[0] - reference)),
                settled_at_s=settled, stable_at_end=bool(run >= round(1 / DT) and stable[-round(1 / DT):].all()),
                rmse_m=float(np.sqrt(np.mean(errors**2))), peak_error_m=float(max(errors)),
                final_error_m=float(errors[-1]), max_offset_m=float(max(radius)),
                final_speed_m_s=float(np.linalg.norm(velocities[-1])),
                saturation_fraction=float(np.mean(np.max(np.abs(commands), axis=1) >= controller.cap)),
                first_boundary_crossing_s=crossing)


def study():
    results = [simulate(p, i, c) for p in PLANTS for i in INITIALS for c in CONTROLLERS]
    summaries = []
    for c in CONTROLLERS:
        rows = [r for r in results if r["controller"] == c.name]
        summaries.append(dict(controller=c.name, cases=len(rows),
                              median_rmse_m=float(np.median([r["rmse_m"] for r in rows])),
                              worst_rmse_m=max(r["rmse_m"] for r in rows),
                              worst_offset_m=max(r["max_offset_m"] for r in rows),
                              boundary_crossings=sum(r["first_boundary_crossing_s"] is not None for r in rows)))
    return dict(model="hypothetical fixed-yaw first-order velocity response; no takeoff/landing",
                flight_validated=False, dt_s=DT, horizon_s=HORIZON, boundary_m=BOUNDARY,
                plants=[asdict(p) for p in PLANTS], initials=[asdict(i) for i in INITIALS],
                controllers=[asdict(c) for c in CONTROLLERS], summaries=summaries, results=results)


# Persistent 9 cm/s drift (17 Dec takeoff hover) present when control starts.
AUTHORITY_DRIFT = 0.09
AUTHORITY_PLANTS = (
    Plant("fb_fit_isotropic_assumption", drift=(0.0, AUTHORITY_DRIFT)),
    Plant("lr_weak_session8", lr_gain=0.34 * FIT_GAIN, drift=(0.0, AUTHORITY_DRIFT)),
    Plant("lr_deadband_4", deadband=4, drift=(0.0, AUTHORITY_DRIFT)),
)
AUTHORITY_CONTROLLERS = tuple(
    Controller(f"{name}_cap{cap}", kp, kd, ki, cap=cap)
    for cap in (4, 8, 12, 16)
    for name, kp, kd, ki in (("PD20_8", 20, 8, 0), ("PD40_16", 40, 16, 0), ("PID20_8_10", 20, 8, 10)))


def authority(duration_s=10.0):
    """Can any structure contain the recorded drift at a given RC cap? Model only."""
    initial = Initial("drift_at_handoff", (0.0, 0.0), (0.0, AUTHORITY_DRIFT))
    return [simulate(p, initial, c, duration_s=duration_s)
            for p in AUTHORITY_PLANTS for c in AUTHORITY_CONTROLLERS]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--authority", action="store_true",
                        help="Write the RC cap / drift containment grid instead of the default study.")
    args = parser.parse_args(argv)
    if args.authority:
        rows = authority()
        with args.output.open("x", encoding="utf-8") as stream:
            json.dump(dict(flight_validated=False, drift_m_s=AUTHORITY_DRIFT, results=rows), stream,
                      indent=2, allow_nan=False)
        for r in rows:
            print(f"{r['plant']:28s} {r['controller']:18s} final {100 * r['final_error_m']:5.1f} cm"
                  f"  peak {100 * r['peak_error_m']:5.1f} cm  saturated {r['saturation_fraction']:.2f}")
        return
    report = study()
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(report, stream, indent=2, allow_nan=False)
    print(json.dumps(report["summaries"], indent=2))


if __name__ == "__main__":
    main()

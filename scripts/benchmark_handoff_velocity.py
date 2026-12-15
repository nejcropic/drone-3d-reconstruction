"""Synthetic pre-takeoff-handoff sensor study and horizontal recovery comparison."""

import argparse
import json
from pathlib import Path

import numpy as np

from scripts.compare_hold_controllers import Controller, PLANTS, simulate
from scripts.compare_takeoff_recovery import INITIALS
from scripts.handoff_velocity import PoseHistory


WINDOWS = (0.15, 0.25, 0.4)
# Assumed noise/latency/acceleration, not identified from laboratory data.
SENSORS = (
    ("clean", 0., 0., 0., 0., False),
    ("noisy", 0.002, 0.02, 0.01, 0., False),
    ("accelerating", 0.002, 0.06, 0.02, 0.3, False),
    ("decelerating", 0.002, 0.06, 0.02, -0.3, False),
    ("tracking_loss", 0.002, 0.02, 0.01, 0., True),
)


def history(initial, sensor, window, seed):
    _, noise, delay, age, acceleration, loss = sensor
    rng = np.random.default_rng(seed)
    tracker = PoseHistory(window_s=window)
    velocity = np.array([initial.velocity[0], 0., initial.velocity[1]])
    position = np.array([initial.offset[0], 0.8, initial.offset[1]])
    axis = 0 if initial.name.startswith("fb") else 2
    a = np.zeros(3)
    a[axis] = acceleration
    for i, t in enumerate(np.arange(-0.6, -age + 1e-8, 1 / 120)):
        # Host receive stamp quantized to 4 ms with bounded jitter. Samples are
        # received in order; position corresponds to an earlier exposure time.
        stamp = min(-age, round((t + rng.uniform(-0.001, 0.001)) / 0.004) * 0.004)
        source_t = t - delay
        xyz = position + source_t * velocity + 0.5 * source_t**2 * a + rng.normal(0, noise, 3)
        tracker.add(stamp, xyz, body=15, session=1, frame=i, valid=not (loss and t > -0.08))
    return tracker.estimate(0.)


def study():
    estimates = []
    for window in WINDOWS:
        for i, initial in enumerate(INITIALS):
            for sensor in SENSORS:
                for seed in range(10):
                    e = history(initial, sensor, window, 100 * i + seed)
                    v = None if e is None else [e.velocity_xyz_m_s[k] for k in (0, 2)]
                    estimates.append(dict(window_s=window, initial=initial.name, sensor=sensor[0], seed=seed,
                                          error_m_s=None if v is None else float(np.linalg.norm(v-np.array(initial.velocity))),
                                          velocity_xz=v))
    sensor_summary = []
    for window in WINDOWS:
        for sensor in SENSORS:
            rows = [r for r in estimates if r['window_s'] == window and r['sensor'] == sensor[0]]
            errors = [r['error_m_s'] for r in rows if r['error_m_s'] is not None]
            sensor_summary.append(dict(window_s=window, sensor=sensor[0], available=len(errors), total=len(rows),
                                       median_error_m_s=float(np.median(errors)) if errors else None,
                                       p95_error_m_s=float(np.percentile(errors, 95)) if errors else None))
    recovery = []
    for plant in PLANTS:
        for initial in INITIALS:
            for mode in ('neutral', 'cold', 'ideal', 'measured'):
                for sensor in (SENSORS[1:4] if mode == 'measured' else (None,)):
                    e = history(initial, sensor, 0.25, 42) if sensor else None
                    if sensor and e is None:
                        recovery.append(dict(mode=mode, plant=plant.name, initial=initial.name,
                                             sensor=sensor[0], estimate_available=False))
                        continue
                    v = None if e is None else [e.velocity_xyz_m_s[k] for k in (0, 2)]
                    c = Controller(mode, 0 if mode == 'neutral' else 20, 0 if mode == 'neutral' else 8,
                                   warm=mode == 'ideal')
                    r = simulate(plant, initial, c, target_xz=(0., 0.), duration_s=12., initial_velocity_estimate=v)
                    r.update(mode=mode, sensor=sensor[0] if sensor else None, estimate_available=True)
                    recovery.append(r)
    summaries = []
    for mode in ('neutral', 'cold', 'ideal', 'measured'):
        for sensor in ([s[0] for s in SENSORS[1:4]] if mode == 'measured' else [None]):
            rows = [r for r in recovery if r['mode'] == mode and r['sensor'] == sensor]
            valid = [r for r in rows if r['estimate_available']]
            summaries.append(dict(mode=mode, sensor=sensor, cases=len(rows), simulated=len(valid),
                                  boundary_crossings=sum(r['first_boundary_crossing_s'] is not None for r in valid),
                                  launch_returns=sum(r['stable_at_end'] and r['first_boundary_crossing_s'] is None for r in valid),
                                  median_peak_offset_m=float(np.median([r['max_offset_m'] for r in valid])) if valid else None))
    return dict(synthetic=True, flight_validated=False, sensor_summary=sensor_summary, estimates=estimates,
                recovery_summary=summaries, recovery=recovery,
                limitations=['Assumed sensor noise, latency and acceleration; no raw flight replay.',
                             'Only initial velocity is noisy in recovery; later feedback is ideal.',
                             'No takeoff, altitude or landing dynamics; boundary crossings are diagnostics.'])


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument('output', type=Path)
    args = parser.parse_args()
    r = study()
    with args.output.open('x', encoding='utf-8') as f:
        json.dump(r, f, indent=2, allow_nan=False)
    print(json.dumps({k: r[k] for k in ('sensor_summary', 'recovery_summary')}, indent=2))


if __name__ == '__main__':
    main()

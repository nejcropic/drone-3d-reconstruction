# Offline horizontal hold sensitivity, 2026-12-15

## Scope

This is a numerical sensitivity study, not a replay of actual flights, a new plant identification, or validation for hardware. The most recent incident report in [LAB_2026-12-15.md](context/LAB_2026-12-15.md) remains authoritative for physical testing. No flight code, limits, or settings changed.

The model uses the documented provisional positive FB pulse fit K=0.0129447 (m/s)/RC, tau=1.2966 s, delay=0.2869 s. The linear first-order velocity response includes constant bias and optional coupling and reverse-command attenuation. LR, reverse FB, drift and cross coupling are hypothetical; the model is fixed yaw and cannot model the takeoff, attitude, inner autopilot, actual command delivery, or landing. Initial offset norms and velocities are drawn from the handoff; relative directions are assumed. The simulated boundary is a diagnostic only, and the post-crossing samples are counterfactual (not a stopping distance).

## Reproduce

From the repository root, using an unused output path:

```powershell
uv run --locked python -m scripts.compare_hold_controllers hold_sensitivity.json
uv run --locked pytest -q tests/test_analyze_hold_trials.py tests/test_compare_hold_controllers.py
```

The JSON contains all scenario definitions and 360 result rows: 6 plant variants x 5 initial conditions x 12 controllers. Each run lasts four seconds, with a 20 Hz controller, common RC scaling, Python integer rounding and 10 ms exact zero-order-hold plant integration. The delay is rounded to the closest 10 ms. The warm-start case assumes exact initial velocity (optimistic upper-information case). The PI variant freezes integration under saturation. Reported RMSE/peak/offset are computed at the control cadence, boundary crossings at the integration cadence.

## Results

| Controller | Median RMSE cm | Worst RMSE cm | Crossings of 0.5 m per 30 scenarios |
|---|---:|---:|---:|
| Neutral | 8.35 | 26.37 | 6 |
| P20 | 7.08 | 25.72 | 3 |
| P15 | 7.44 | 25.84 | 4 |
| P10 | 7.68 | 26.01 | 6 |
| PD20/8 | 6.68 | 25.57 | 3 |
| PD15/8 | 7.04 | 25.63 | 3 |
| PD10/8 | 7.35 | 25.78 | 4 |
| PD20/4 | 6.91 | 25.63 | 3 |
| PD15/4 | 7.22 | 25.73 | 3 |
| PD10/4 | 7.45 | 25.89 | 5 |
| PD20/8 warm | 6.52 | 25.50 | 3 |
| PI15/2 | 7.27 | 25.81 | 3 |

The exact-velocity warm start changes median RMSE by only about 2.4% from PD20/8. Smaller Kp and the tested PI did not improve this matrix. Even the warm case crosses the 0.5 m radius with slow/weak response in trial1-aligned (1.44 s) and trial3-aligned (2.90 s), and weak LR in trial3-aligned (3.89 s). In the small-motion, unbiased nominal case the ±4 integer-command PD produces the same 1.92 cm RMSE as neutral commands (quantization in this assumed model). These counts are not probabilities of an actual failure.

The worst simulated offset is approximately 0.57 m even without external control, far smaller than the reported 1.46 m maximum recorded offset including landing/later motion. This comparison is not like-for-like: the four-second model deliberately excludes takeoff and landing. It cannot provide a conservative bound on physical displacement. No controller is flight-qualified.

## Handoff

- Use the actual raw recordings, align RC dispatch and poses, check axes/yaw and fit uncertainty across sessions; do not infer missing LR or reverse response from nominal FB.
- Investigate velocity estimation using pre-control poses and ground-relative flight envelope accounting. Warm start alone is insufficient.
- Review the blocked takeoff and LAND/landing architecture, native stability and recovery independently of tracking gains. Confirm the physical setup and aircraft before further authorized testing.
- Compare the live controller's variable pose timestamps, yaw and command implementation with this simplified fixed-yaw model; extend only with measured evidence. Keep recorder independent of flight and retain incomplete sessions.
- Full repo tests and hardware validation remain outstanding.

## Verification

The exact new Python files and previously added diagnostic files were tested in an isolated Python environment with NumPy 2.3.5 and pytest 9.0.2: 9 passed (2.24 s), then the study CLI completed. This was not the full locked repository suite. Raw measurement files could not be materialized from Library; the numerical inputs are the documented summary, not refitted raw data.

## Launch-relative handoff study

The new offline study compares holding the first airborne position against
returning above the original launch point. The target uses absolute OptiTrack
coordinates (x_ground, y_ground + height, z_ground); the reported height is
relative to the table. Height 0.8 m is an illustrative target, not a measured
post-takeoff value. The example 0.30 m airborne height is below the existing
0.35 m airborne bound. No guard is changed. UD dynamics are not identified,
so the study calculates vertical error but does not simulate altitude control.

```powershell
uv run --locked python -m scripts.compare_takeoff_recovery takeoff_recovery.json
uv run --locked pytest -q tests/test_analyze_hold_trials.py tests/test_compare_hold_controllers.py tests/test_compare_takeoff_recovery.py
```

192 counterfactuals: six plant assumptions, eight initial conditions (25 cm
offset along either axis, four initial speeds), two PD initializations, two
targets, 12 s each. A launch-region return requires error <= 5 cm and speed
<= 3 cm/s for the last second without crossing the existing 0.5 m radius.
This is a numerical performance criterion, not a safety guarantee.

| Target / initialization | Stable at end / 48 | Launch-region returns / 48 | Boundary crossings / 48 | Median final target error |
|---|---:|---:|---:|---:|
| Airborne / zero | 18 | 0 | 6 | 12.03 cm |
| Airborne / warm | 18 | 0 | 6 | 12.09 cm |
| Launch / zero | 16 | 16 | 6 | 12.89 cm |
| Launch / warm | 16 | 16 | 6 | 12.89 cm |

Nominal isotropic model, FB initial offset 25 cm, ideal warm initialization:

| Initial outward speed | First settled interval completed | Final error | Peak launch offset |
|---|---:|---:|---:|
| 0 cm/s | 7.50 s | 0.75 cm | 25.00 cm |
| 10 cm/s | 9.95 s | 1.17 cm | 31.70 cm |
| 21 cm/s | not within 12 s | 4.45 cm | 42.53 cm |

Warm initialization assumes the exact velocity; it does not demonstrate a
real-time estimator. The fixed-yaw plant begins after takeoff, and neither
actual takeoff, landing, vertical dynamics nor safe stopping is modeled.
The 13 focused tests passed locally in 5.95 s and the study CLI completed.
No live controller, hardware configuration or safety checks were modified.
The full locked suite was not run. Follow the December 15 incident handoff
before any hardware trial; these results do not authorize a flight.

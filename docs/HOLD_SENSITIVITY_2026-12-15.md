# Offline horizontal hold sensitivity, 2026-12-15

The following sections record successive offline studies at the time they
were run. For the subsequent supervised SDK integration and current physical
restrictions, see [horizontal hold](HORIZONTAL_HOLD_TEST.md).

## Scope

This is a numerical sensitivity study, not a replay of actual flights, a new plant identification, or validation for hardware. The most recent incident report in [LAB_2026-12-15.md](context/LAB_2026-12-15.md) remains authoritative for physical testing. No flight code, limits, or settings changed.

The model uses the documented provisional positive FB pulse fit K=0.0129447 (m/s)/RC, tau=1.2966 s, delay=0.2869 s. The linear first-order velocity response includes constant bias and optional coupling and reverse-command attenuation. LR, reverse FB, drift and cross coupling are hypothetical; the model is fixed yaw and cannot model the takeoff, attitude, inner autopilot, actual command delivery, or landing. Initial offset norms and velocities are drawn from the handoff; relative directions are assumed. The simulated boundary is a diagnostic only, and the post-crossing samples are counterfactual (not a stopping distance).

## Reproduce

From the repository root, using an unused output path:

```powershell
uv run --locked python -m scripts.diagnostics.compare_hold_controllers hold_sensitivity.json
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

## Causal velocity estimation at handoff

The user prioritizes containing drift over fast recovery. PoseHistory in
src/drone_capture/flight/handoff_velocity.py is an offline candidate for a rolling causal
least-squares XYZ velocity estimate, with a default 250 ms window and
120 ms minimum observed span. It handles duplicate receive timestamps and
invalid tracking, body/stream changes, reordered frames, gaps and stale data.
The caller must serialize access and feed the same configured body/session;
this is not yet a live tracker integration. The estimate is a slope over
the recent window, not an instantaneous, delay-compensated velocity.
Its absence is explicit, never replaced with an assumed zero.

Reproduce with a new output file:

```powershell
uv run --locked python -m scripts.benchmark_handoff_velocity handoff_velocity.json
uv run --locked pytest -q tests/test_handoff_velocity.py tests/test_compare_hold_controllers.py tests/test_compare_takeoff_recovery.py tests/test_analyze_hold_trials.py
```

1200 synthetic estimates (3 windows, 8 initial states, 5 sensor scenarios,
10 seeds); 288 horizontal recovery simulations. Noise 2 mm, delay 20–60 ms,
sample age 10–20 ms, receive jitter and acceleration +/-0.3 m/s² are assumed.
The simulated sensor errors affect only the initial velocity estimate; the
subsequent plant feedback is ideal, not a sensor-in-loop validation.
Tracking-loss scenarios returned no estimate (0/80 available at each window).

| Window | Median XZ error with noisy constant speed (cm/s) | Median with positive acceleration (cm/s) |
|---|---:|---:|
| 150 ms | 1.10 | 4.76 |
| 250 ms | 0.64 | 6.18 |
| 400 ms | 0.27 | 8.58 |

A 250 ms window is a candidate compromise, not a calibrated optimum.
For each configuration 48 recovery scenarios, initial offset 25 cm:

| Method | Crossings of 0.5 m | Launch returns | Median peak offset (cm) |
|---|---:|---:|---:|
| Neutral | 15 | 0 | 39.67 |
| PD zero initial velocity | 6 | 16 | 31.12 |
| PD ideal initial velocity | 6 | 16 | 31.14 |
| PD noisy estimated initial velocity | 6 | 16 | 31.14 |
| PD accelerating estimated initial velocity | 6 | 16 | 31.15 |
| PD decelerating estimated initial velocity | 6 | 16 | 31.13 |

The 60% reduction in crossing count versus neutral is specific to the
hypothetical scenario matrix, not a real-world probability. The six residual
crossings and lack of takeoff/landing dynamics remain blockers for physical
validation. Initializing velocity did not materially reduce crossings here.
The estimator is available for further integration and comparison; no live
controller, flight limit, or authorization changed.

Local isolated Python verification: 22 focused tests passed in 6.60 s and
the benchmark completed. Full locked repository tests and raw-data replay
remain outstanding. Follow the December 15 incident handoff.

## Shared horizontal launch handoff candidate

`src/drone_capture/flight/horizontal_hold_math.py` extracts the existing experimental horizontal
PD math, velocity filter, settings, and volume check without changing their
implementation. The original horizontal hold script imports these names, so
its live behavior and default parameters remain unchanged.

`src/drone_capture/flight/launch_handoff.py` combines the rolling pose history with the
launch-relative XYZ reference. It accepts snapshots with the existing
OptiTrack field names and seeds the same Velocity filter used by the live
horizontal hold experiment. The first LR/FB command is calculated but never
sent. The candidate requires a fresh airborne anchor within the existing
volume, same body and stream, and coherent recent velocity observations.
An identity change is latched. Missing, stale, future or incoherent samples
do not authorize a command. The target height is relative to launch; the
vertical channel is not controlled by this component.

The tests cover the direction of the candidate command at four yaw angles,
filter initialization, the existing volume bounds, stale/changed tracking
and timing coherence. These use simulated snapshots, not a NatNet connection.
The existing recorder is not yet wired to observe(), and the candidate is not
called by the live flight path. A live integration should use the existing
single pose consumer and a coherent anchor/velocity handoff; avoid a second
NatNet queue consumer or waiting for history while airborne. Review how to
handle a missing estimate through the existing landing/recovery policy.
The unresolved blocking takeoff and landing dynamics and the lab incident
remain outside this component.

Local verification of the extracted pure math and candidate files:
33 focused offline tests passed in 6.32 s, including 11 new test cases.
The changed import in the full live script and the locked repository suite
have not been executed in this environment. No hardware connection was made.

## Recorder integration and shadow handoff

The calibration recorder now accepts an optional bounded on_pose callback on
its existing pose-consumer thread, after a CSV row is persisted and counted.
No second NatNet consumer is created. Callback exceptions follow the existing
recorder failure path; all prior continuity and cleanup checks remain.

The experimental horizontal hold runner now records host times for takeoff
authorization, blocking SDK return, accepted airborne pose and control start,
along with actual launch-relative height and XZ drift. The authorization time
precedes the backend takeoff call; the first real RC dispatch is already in
commands.csv. These are host observations, not proof of aircraft actuation.

An optional --handoff-shadow-height-m argument enables a passive candidate
calculation from the recorder's coherent snapshot/history, using the existing
pose conversion and horizontal PD math. Its result (including initial velocity,
reference and proposed LR/FB) is written to trial.json; it is **never dispatched**.
The actual hold controller still uses its existing airborne reference and
velocity initialization. No live flight settings, gains, RC limits, safety gates,
or default command generation are changed. Example offline CLI check only:

```powershell
uv run --locked python -m scripts.flight.horizontal_hold --handoff-shadow-height-m 0.8
uv run --locked pytest -q tests/test_handoff_recorder_integration.py tests/test_launch_handoff.py tests/test_calibration_recorder.py
```

0.8 m is illustrative, not an identified native takeoff altitude. The shadow
snapshot can differ slightly from the live control anchor. The shadow callback
adds bounded CPU work to the recorder; Windows timing is not verified. Failure
to produce a shadow estimate is logged as unavailable, not replaced by zero.
A candidate command is not authorization to fly.

SDK source review: _SdkDriver.flight calls backend.takeoff synchronously before
yielding, and subsequent RC dispatch requires the SDK owner context. The
recorder can observe motion during this interval but cannot stop it. Do not send
RC concurrently with takeoff or change protocol/reply ownership merely to
shorten the delay. A real controlled takeoff/landing architecture requires
further review and hardware evidence after the documented incident.

Local verification: 36 focused tests passed (including 3 new integration tests)
in an isolated Python environment using the recorder, storage functions and
synthetic snapshots. The modified recorder and handoff files and new tests were
hash-checked against the committed blobs. This was not the full locked repo
suite, actual live entry point, SDK or real NatNet validation.

## Shared feedback execution and launch-return review

The actual horizontal hold RC callback is extracted as run_hold_control in
scripts/flight/horizontal_hold.py. The physical entry point uses it with the
original airborne reference and zero velocity initialization. The function can
also consume the launch handoff state and seeded velocity in a fake SDK
context. This candidate corrects XZ towards the launch position from the first
tick. It retains the observed airborne Y and yaw for drift checks. Immediate
feedback is required; the neutral phase is not used in the candidate. Existing
gain/RC limits, pose guard, telemetry checks, duration, and landing ownership
are unchanged. There is deliberately no physical launch-return CLI switch
pending critical integration and safety review.

A deterministic fake SDK calls the shared callback at 20 Hz for four seconds,
starting 25 cm from launch with 10 cm/s outward motion. The hypothetical
one-axis plant uses the provisional FB gain and time constant but no delay,
wind, yaw, takeoff or landing dynamics.

| Metric | Old airborne reference | Launch reference and velocity seed |
|---|---:|---:|
| First FB command | 0 | -4 |
| RC dispatch count | 80 | 80 |
| Peak sampled horizontal launch offset | 33.08 cm | 30.39 cm |
| Final launch offset | 31.31 cm | 22.40 cm |

This is a software integration check, not a robustness benchmark or flight
authorization. The previous delayed sensitivity study and incident remain
relevant. Six new tests cover candidate execution, missing seed, stale
telemetry, horizontal boundary, altitude drift, and neutral-phase rejection.
42 focused tests passed locally in 6.50 s with the available subset of exact
repository files, and the original CLI dry-run completed without hardware.
The full locked suite, real SDK timing, takeoff/landing and UD remain
unverified.

The subsequent integration test uses the pinned SDK with a synthetic UDP
peer, a real recorder thread and a simulated clock. With a one-second takeoff
reply delay, 10 cm of world +X drift at 10 cm/s and the identity marker
quaternion, the first dispatch is LR −3, FB 0 at the reply tick.
There is no scheduled post-reply wait. Actual host latency and physical
containment remain unmeasured.

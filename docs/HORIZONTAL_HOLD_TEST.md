# Experimental horizontal position hold

Separate laboratory experiment, not the production orbit controller.
The manual calibration supports RB nose -Z, and the longer FB pulse supports
the positive forward command. LR remains uncalibrated. The tentative PD gains
are 20 RC/m and 8 RC/(m/s), with a conservative channel cap of 4. No altitude
or yaw actuation, no feedforward, and no movement reference. Two seconds of
neutral commands followed by four seconds of horizontal feedback. The fixed
reference is the first checked airborne pose. Retains the existing SDK
scheduler, landing/recovery, tracking and telemetry supervision. The local
empty-area volume is independent of orbit/object geometry. Confirm a protected
space with safe landing surface, observer, independent recovery and at least
one metre clear radius, and inspect the aircraft after previous edge landing.
No flight if any prerequisite is unresolved. A boundary is a stop request,
not a guarantee of stopping distance.

Offline:
```powershell
uv run --locked python -m pytest -q tests/test_horizontal_hold_math.py
uv run --locked python -m scripts.test_horizontal_hold
```

Only after physical safety and normal native hover/landing are verified,
a supervised baseline-only trial is available:
```powershell
uv run --locked python -m scripts.test_horizontal_hold --baseline-only --fly
```
The experimental PD comparison is available with explicit operator consent:
```powershell
uv run --locked python -m scripts.test_horizontal_hold --fly
```

Records: data/horizontal_hold/session_*/ (including trial.json with per-phase
horizontal RMS and maximum deviation, raw poses and command call timings).
A completed test does not establish repeatability or prove LR calibration.
The controller math was tested separately; SDK integration and physical flight
have not been validated. Do not treat this experiment as authorization for
the full orbit.

## Bounded parameter comparison

The original defaults remain unchanged. The new options allow smaller gains
and RC caps, and a shorter neutral phase (0–2 s). The active phase remains
four seconds. Zero neutral time means feedback starts after the existing
checked airborne pose and telemetry readiness, not during SDK takeoff.
No translation reference is introduced. Use the same physical precautions
and do not continue if tracking or native flight is unreliable.

Offline example (no hardware connection):
```powershell
uv run --locked python -m scripts.test_horizontal_hold --baseline-s 0 --kp 20 --kd 8 --rc-limit 4
```

Record settings and compare equal-duration portions, saturation fraction and
first/final/maximum error. The options cannot raise the previous gain or RC
limits; LR calibration, altitude control and orbit behavior are unchanged.

## Offline comparison of recorded trials

Run from the repository root without connecting to hardware:

```powershell
uv run --locked python -m scripts.analyze_hold_trials data/horizontal_hold/session_1 data/horizontal_hold/session_2
uv run --locked pytest -q tests/test_analyze_hold_trials.py
```

Replace the example paths with actual session directories. Each must contain
trial.json, measurements.csv and commands.csv. The report retains failed trials,
including those with zero RC calls. It reports host command cadence, recorded
horizontal displacement from launch, and a least-squares XZ velocity estimate
using up to 0.4 s of continuous valid observations before the first RC call.
Tracking gaps are not bridged for this estimate. Post-call displacement may
include landing or movement after landing, not a measured stopping distance.
The script does not identify a plant, modify flight settings or authorize flight.
The December 15 incident and hardware validation requirements remain in
[the lab handoff](context/LAB_2026-12-15.md).

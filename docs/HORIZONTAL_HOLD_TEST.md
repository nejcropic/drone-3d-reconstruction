# Experimental horizontal position hold

**Physical testing is on hold after the [December 15 incident](context/LAB_2026-12-15.md#8-štirje-zadnji-poskusi-brez-začetnega-čakanja).**
The software checks below use simulated inputs. No parameter sweep or
physical stopping-distance measurement is implied. The [December 17 review](context/LAB_2026-12-17.md)
shows that RC ±4 cannot contain the recorded 8-9 cm/s takeoff drift.

## Choose a plan offline

```powershell
uv run --locked python -m scripts.flight.horizontal_hold --launch-return
uv run --locked python -m scripts.flight.horizontal_hold --baseline-only
uv run --locked python -m scripts.flight.horizontal_hold --baseline-s 0 --handoff-shadow-height-m 0.8
```

- `--launch-return` starts four seconds of PD at the first available RC slot
  after SDK acknowledgement. The target is the original ground XZ. The
  recorder supplies a single fresh airborne pose and the XYZ slope from the
  last 250 ms of takeoff (at least 120 ms of observations). A missing or
  inconsistent estimate leads to LAND without waiting for more history.
  Every tick uses the latest checked yaw, including the first tick. A newer
  frame can therefore change the command proposed in `handoff.first_lr_fb`.
- The default comparison holds the first airborne XZ with zero initial
  velocity, after two seconds of neutral RC. `--baseline-only` ends after
  that neutral phase. `--handoff-shadow-height-m` records a prediction only.
  Neither option can be combined with launch return.
- Defaults are Kp 20 RC/m, Kd 8 RC/(m/s), common scaling to ±4 per channel
  and a 0.2 s velocity filter. `--kp`, `--kd`, `--rc-limit` and `--baseline-s`
  can reduce these settings or the neutral interval. Launch return requires
  both gains positive and zero neutral time. The short trial measures initial
  containment. A complete return may take longer than four seconds even in
  the [nominal model](HOLD_SENSITIVITY_2026-12-15.md#launch-relative-handoff-study).

## Conditions for one supervised trial

Before adding `--fly` on Windows, obtain separate hardware authorization.
Inspect the aircraft after impact. Verify the configured body, -Z nose, +X
right and +Y up, both signs of LR and FB at two headings, braking, hover,
operator abort and landing. The current lab evidence lacks repeatable LR and
reverse FB measurements. No calibrated response matrix is loaded here.

Use an independently contained, empty floor area with an observer, clear
ceiling and a safe landing surface throughout the possible drift area.
Exclude tables, edges, objects and people. Allow for aircraft size, delay,
braking and landing drift beyond the previously recorded 1.48 m excursion.
That observation cannot establish sufficient clearance. If any condition
is uncertain, do not type `VZLET`.

- From authorization through the SDK takeoff wait, monitor the recorder,
  fresh pose, yaw, battery, telemetry and operator keys. The local 8 s
  timeout limits unsteered exposure even if the SDK reply is lost. No
  concurrent RC or battery queries. Space/Esc requests LAND, E explicitly
  cuts motors with a risk of falling. Neither key can interrupt blocked I/O.
- The 0.50 m launch radius and 1.50 m ceiling apply during ascent too.
  Allow 2 cm of floor measurement tolerance during ascent. Require height
  above 0.35 m at handoff and throughout control. Height is measured
  relative to the original ground Y. Record the observed airborne height
  and limit further drift to 0.20 m to detect loss of vertical hold.
  Yaw change beyond 20° on takeoff or 15° during control indicates unexpected
  rotation. UD and yaw remain zero because their responses are unverified.
- During launch return, request LAND as soon as `projected_touchdown_offset`
  reaches the radius: the XZ offset extrapolated at the measured velocity
  over `land_travel_s(h)` = 0.7 s + h / 0.38 m/s, plus ½·0.03 m/s²·T² for the
  horizontal acceleration seen during the LAND descent. Two measured LAND
  descents from 0.75-0.77 m set these values
  ([dynamics review](context/DYNAMICS_2026-12-17.md#5-land-travel-and-the-05-m-boundary-measured--replay)).
  The check runs during the takeoff ACK wait (250 ms recorder estimate)
  and on every PD tick (filtered velocity). It is not a stopping distance
  and cannot predict LR response. Each new SDK state packet is stored in
  `trial.json` → `sdk_state` for offline comparison. Position RMSE, saturation and convergence
  are diagnostics only.
- After every takeoff attempt keep the session open until `PRISTAL` confirms
  ground contact and stopped motors. LAND, RECONNECT and manual EMERGENCY
  remain available in recovery. A delayed ACK can be ambiguous. Neutral RC
  and LAND do not guarantee horizontal stopping. See [SDK recovery](context/VARNOST_LETENJA.md#sdk-reconnect-in-offline-priklop-regulatorja).

## Evidence and orbit reuse

`data/horizontal_hold/session_*/` stores raw poses through recovery, SDK
feedback call timings and `trial.json`. Compare equal windows, first/last
and peak launch offset, velocity, height, saturation and motion after the
last call. A failed trial can still have a confirmed physical landing.

The pose conversion, velocity initialization and bounded XZ feedback can
support a future stationary entry phase. The orbit has a moving reference,
velocity feedforward, object clearance, altitude, yaw and video requirements.
Keep its controller separate until the response and transition are verified.
Do not apply the marker-axis conversion twice or combine these RC gains with
the orbit's inverse response matrix.

## Offline comparison of recorded trials

Run from the repository root without connecting to hardware:

```powershell
uv run --locked python -m scripts.diagnostics.analyze_hold_trials data/horizontal_hold/session_1 data/horizontal_hold/session_2
uv run --locked pytest -q tests/test_analyze_hold_trials.py
```

Replace the example paths with actual session directories. Each must contain
trial.json, measurements.csv and commands.csv. The report retains failed trials,
including those with zero RC calls. It reports host command cadence, recorded
horizontal displacement from launch, and a least-squares XZ velocity estimate
using up to 0.4 s of continuous valid observations before the first RC call.
Tracking gaps are not bridged for this estimate. Post-call displacement may
include landing or movement after landing, not a measured stopping distance.
Height thresholds also give the unsteered hover between reaching 95 % of
the handoff height and the takeoff ACK, and the offsets at control end and
at touchdown (first pose below 3 cm).
The script does not identify a plant, modify flight settings or authorize flight.
The December 15 incident and hardware validation requirements remain in
[the lab handoff](context/LAB_2026-12-15.md).

# AI Handoff — Regulator / Drone / OptiTrack Flight Control

> **Mode:** context ingestion only  
> **Current known baseline:** `regulator_2_9_1_capture_150_images_y_down_200.py`  
> **Do not immediately tune or rewrite the controller after reading this file.**

---

# 1. What this subsystem does

This subsystem uses OptiTrack pose feedback to control a DJI Tello in closed loop.

The Tello still runs its own onboard stabilization. The external controller therefore does **not** command motors directly. It sends Tello RC commands that behave more like velocity intentions superimposed on the Tello's own controller.

The external loop uses:

- OptiTrack/Motive position and rigid-body orientation;
- NatNet to receive the pose in Python;
- filtered position-derived velocity;
- world-frame X/Z controller;
- yaw-dependent world-to-Tello command mapping;
- Y altitude controller;
- center-facing yaw controller;
- safety state machine;
- continuous phase-free circular trajectory.

---

# 2. Known working lab configuration

## Motion capture

Historically used:

```text
Motive: 2.3.7
rigid body: TELLO_RB
rigid body ID: 1
markers: 4 in the current known rigid-body configuration
```

Known working NatNet configuration on the lab PC:

```text
server IP: 127.0.0.1
client IP: 127.0.0.1
unicast:   true
rigid body ID: 1
```

Multicast previously produced:

```text
WinError 10013
```

Loopback + unicast solved the working communication path.

NatNet messages historically showed versions around:

```text
NAT_CONNECT 4 1 0 0
```

with the client resetting requested version around:

```text
3 1 0 0
```

Do not change this networking setup casually if it is currently working.

---

# 3. Coordinate conventions: do not guess signs

A large amount of early debugging came from incorrect intuitive assumptions about coordinate frames.

Do **not** assume:

```text
OptiTrack X == Tello forward
OptiTrack Z == Tello right
```

The current controller uses an empirical yaw-aware 2x2 horizontal mapping.

Known mapping constants in the current branch:

```python
LR_COLUMN = (-0.000733, +0.001878)
FB_COLUMN = (+0.001707, +0.000238)
CALIBRATION_YAW = 0.0
```

These columns describe measured world-X/Z response to Tello left-right and forward-back RC around the calibration yaw.

The columns are rotated according to current measured yaw and inverted to obtain RC commands for desired world-frame X/Z velocity.

This mapping was experimentally derived. Do not replace it with a textbook body-frame rotation matrix without first proving that the new convention matches the physical system.

## Yaw convention

Current known empirical yaw gain used by the yaw controller:

```text
FIXED_YAW_GAIN_DEG_PER_S_PER_RC ≈ -0.380
```

The sign matters: positive Tello yaw RC did not correspond to positive OptiTrack yaw in the intuitive way.

A historical camera-versus-rigid-body yaw offset of approximately `-7.94°` was observed at one point, but this is **not** a full camera extrinsic calibration and should not be reused blindly.

---

# 4. Current controller structure

## Control frequency

```text
CONTROL_HZ = 20 Hz
CONTROL_PERIOD = 0.05 s
```

## Horizontal X/Z control

Current baseline is PD in world-frame position/velocity with reference-velocity feed-forward for the orbit.

For a moving reference:

```text
u_x = v_ref_x + Kp_x * e_x - Kd_x * (v_x - v_ref_x)
u_z = v_ref_z + Kp_z * e_z - Kd_z * (v_z - v_ref_z)
```

Current default gains:

```text
KpX = 0.50
KdX = 0.34
KpZ = 0.50
KdZ = 0.34
```

The default active controller is PD only. Historical bias-estimator code exists, but the current CLI restricts controller choice to `pd` and the proven baseline has zero horizontal bias.

### Hover authority

```text
max horizontal world speed: 0.045 m/s
max horizontal RC:          15
horizontal RC slew:         60 RC/s
```

### Circle authority

```text
max circle world speed:     0.10 m/s
max circle horizontal RC:   45
circle RC slew:             100 RC/s
```

Do not confuse the hover and circle limits. The circle intentionally has more horizontal authority.

---

# 5. Vertical Y controller

Current baseline is a **clean PD**, not PID:

```text
e_y = y_ref - y

effort = KpY * e_y - KdY * v_y
```

Current defaults:

```text
KpY = 0.65
KdY = 0.36
```

There is intentionally:

```text
no integral
no Y direction guard
no hard minimum UD patch
```

The actuator mapping is asymmetric because upward and downward Tello response were empirically different.

Current `2.9.1` scaling:

```text
upward effort -> RC scale:   170
downward effort -> RC scale: 200
max UD up:                   +20
max UD down:                 -18
max requested down speed:    0.110 m/s
vertical slew:               60 RC/s
```

## Why downward scale changed

A `2.9.0` capture run using a downward scale of approximately `300` developed a fast descent late in the orbit and safety-aborted around 288°.

The next branch reduced downward scale to `200`, while preserving the rest of the 2.8.6/2.9.0 orbit logic.

A later `2.9.1` flight completed the full orbit and captured 150/150 images.

This is an important example of the project's methodology: the change was made in response to measured flight behavior, not because one theoretical controller form was preferred.

---

# 6. Vertical recovery is safety logic, not the nominal controller

The code contains vertical recovery logic for dangerous disturbances.

Examples include:

- fast downward motion -> command upward recovery;
- sustained upward disturbance with enough ground clearance -> controlled downward recovery;
- abort if the recovery does not stop the dangerous motion within bounded time/distance.

A recovery event means the flight may still complete safely, but it is not considered a perfectly clean Y-controller pass.

Do not delete recovery logic merely to make metrics look cleaner.

---

# 7. Yaw controller

Yaw control points the rigid body/camera approximately toward the circle center.

Conceptually:

```text
yaw_error = wrapped(target_yaw - measured_yaw)

requested_yaw_rate =
    target_rate_feedforward
    + Kp_yaw * yaw_error
    + Kd_yaw * (target_rate - measured_rate)
```

Current constants include approximately:

```text
Kp yaw = 0.60
Kd yaw = 0.14
max yaw rate command = 22 deg/s
max yaw RC = 60
minimum effective yaw RC = 5
yaw RC slew = 80 RC/s
```

The center-facing moving target uses a filtered estimate of actual orbit angular rate as feed-forward.

Yaw tracking during the fastest verified orbit is not perfect. Recent runs show roughly 10–17° error, but the drone still completed the orbit and captured a spatially complete dataset.

Do not assume yaw must be nearly perfect before reconstruction is useful. The practical threshold depends on whether the object remains well framed and whether COLMAP can register the images.

---

# 8. Reference capture sequence

The current controller deliberately avoids taking a reference immediately after takeoff.

## Ground reference

Before takeoff, the rigid body must be stable for a defined period.

Representative constraints:

```text
ground capture duration:    0.80 s
ground capture timeout:     5.0 s
max position range:         12 mm
max yaw range:              4°
```

This establishes ground position/yaw and supports geofence and altitude calculations.

## Air reference

After takeoff, the controller waits for a quality stable window rather than using an emergency/urgent reference.

Typical criteria include:

```text
settle minimum:                    1.50 s
stable continuously:              >= 0.50 s
horizontal speed:                 <= 0.060 m/s
vertical speed:                   <= 0.030 m/s
yaw rate:                         <= 4 deg/s
horizontal reference position span <= 12 mm
vertical reference span            <= 10 mm
yaw reference span                 <= 2 deg
reference timeout:                8 s
```

If a good reference cannot be obtained, the experiment should be invalidated rather than silently accepting a bad one.

---

# 9. Current flight state machine

The current capture branch follows roughly:

```text
startup
  ↓
wait for fresh OptiTrack pose
  ↓
connect Tello / check battery
  ↓
user confirmation
  ↓
initialize capture session
  ↓
ground_capture
  ↓
takeoff
  ↓
confirm airborne with OptiTrack
  ↓
settling
  ↓
quality air reference
  ↓
control_grace
  ↓
center_align
  ↓
circle
  ↓
zero RC
  ↓
landing
  ↓
write capture + flight results
```

The sequence matters. It was built to stop poor takeoff/pose conditions from contaminating the control reference.

---

# 10. Current orbit design

## Geometry

Current defaults:

```text
radius:                 0.50 m
direction:              CW
nominal angular speed:  8 deg/s
ramp:                   1.5 s
```

If no explicit center is supplied, the center is placed approximately one radius in front of the air-reference heading.

## Phase-free radial tracking

A major design decision from the 2.8.x series is that the controller does **not** aggressively chase a time-based angular phase.

Instead, during the circle:

1. determine the drone's actual polar angle around the center;
2. project to the nearest point on the ideal circle;
3. use position feedback mainly to correct radial error;
4. provide tangential reference velocity to keep moving around the circle.

This avoids unnecessary phase-chasing and is better suited to image capture because spatial coverage matters more than exact schedule phase.

---

# 11. Important nominal-vs-actual speed discrepancy

The current parameter:

```text
circle angular speed = 8 deg/s
```

would nominally imply about 45 s per revolution, plus ramp.

However verified physical flights completed the actual 360° orbit in roughly:

```text
~19-20 s
```

This is a real discrepancy and should be remembered.

Do **not** automatically conclude that the circle algorithm is broken. The capture scheduler is based on actual OptiTrack angular progress, so spatial sample spacing remains correct.

The discrepancy matters primarily for:

- motion blur;
- yaw lag;
- exposure;
- battery and dynamics;
- whether reconstruction quality would benefit from deliberately slower physical motion.

Do not change it until image/reconstruction evidence shows that it is a bottleneck.

---

# 12. Tracking dropout handling

Important timing constants:

```text
fresh pose age:             80 ms
short tracking grace:       60 ms
pose timeout:               200 ms
```

Brief Motive invalid frames no longer cause an immediate full controller reset.

During the short grace window:

- no new active RC command is computed/sent;
- the last Tello RC command is left untouched for only a very brief time;
- if tracking returns, control resumes;
- if loss persists past the grace, RC is zeroed and controller/filter state is reset;
- if pose age reaches the longer timeout, the flight aborts safely.

This was introduced after real tracking dropouts were observed. Do not remove the distinction between a single dropped frame and sustained tracking loss.

---

# 13. Key safety constraints

The current branch includes multiple safety layers. Typical defaults include:

```text
minimum battery:              50%
absolute horizontal geofence: 1.25 m
pre-circle air displacement:  0.18 m
circle path/radial limit:     0.18 m
vertical air displacement:    0.18 m
max yaw target error:         25°
max height default:           1.20 m
min airborne height:          0.28 m
max flight time:              90 s
pose timeout:                 0.20 s
```

Recent successful tests sometimes used:

```text
--max-height 1.45
```

Key safety behaviors:

- low battery prevents takeoff;
- bad/stale tracking prevents or aborts flight;
- geofence violations abort;
- vertical runaway invokes recovery and possibly abort;
- dangerous yaw/path errors abort;
- Ctrl-C / user quit leads to cleanup and landing;
- zero RC is sent before landing attempts;
- landing is checked with both SDK behavior and OptiTrack height when available.

Safety logic is part of the proven system. Treat changes to it as real experiments.

---

# 14. Latest verified performance snapshot

Best recent `2.9.1` capture run:

```text
circle complete:              yes
actual progress:              360.3°
active XZ duration:           ~19.43 s
RMS radial/path error:        15.4 mm
max radial/path error:        29.2 mm
horizontal saturation:       0%
max horizontal RC:           26 / allowed circle 45
tracking valid/invalid:       2482 / 0
max control gap:              12.9 ms
tracking healthy:             yes

Y RMS:                        28.5 mm
Y max:                        53.0 mm
Y final error:                -23.4 mm
Y recovery events:            1

Yaw RMS:                      11.5°
Yaw max:                      17.2°
```

Interpretation:

- XZ orbit geometry is already quite strong;
- tracking was excellent in this run;
- Y is usable but not perfectly clean;
- yaw lags the center target but remains functional;
- further controller tuning should be justified by image/reconstruction needs rather than done automatically.

---

# 15. Version milestones worth knowing

A simplified history:

```text
2.1          safety-oriented early controller
2.2          early hover
2.6.x        mapping, yaw, step/return, vertical behavior, safety development
2.6.17+      mature step-era branch
2.7.0        clean X/Z hover experiments
2.7.1.x      clean Y PD work
2.8.0        continuous circle + center-facing yaw
2.8.1        faster/larger circle; phase-chasing proved undesirable
2.8.2        phase-free radial capture orbit
2.8.3        actual-orbit-rate yaw feed-forward; reliable 360° behavior
2.8.4        yaw/capture diagnostics
2.8.5        smoothed actual orbit-rate yaw FF
2.8.6        short tracking grace
2.9.0        froze orbit logic + 150-image capture
2.9.1        reduced downward Y actuator scale 300 -> 200
```

Do not assume that every intermediate file is equally important. The important idea is the progression of experimentally validated decisions.

---

# 16. Known cleanup issues that are not necessarily flight-control failures

## NatNet shutdown race

After otherwise successful runs, the NatNet keep-alive thread may print:

```text
OSError: [WinError 10038] An operation was attempted on something that is not a socket
```

The flight, landing, capture and result saving can already be complete when this appears.

This currently looks like a client-thread cleanup race rather than an in-flight controller failure.

Do not confuse it with a tracking failure during flight.

## Version-label mismatch

The `2.9.1` file still contains several printed descriptions, output stems and docstrings that say `2.9.0`.

This is technical debt. Fixing labels should not change control behavior.

---

# 17. AI behavior after reading this file

Do not immediately answer with a proposed new PID, MPC, Kalman filter, ROS migration or class hierarchy.

Instead, retain the following mental model:

- the drone already performs a strong closed-loop orbit;
- the best current XZ result is on the order of centimetres, not tens of centimetres;
- Y and yaw are the weaker control dimensions;
- actual image/reconstruction quality may now be a more important bottleneck than XZ control;
- safety and empirical mapping must be preserved;
- if the user later provides a new log, analyze that log before suggesting a controller change.

Wait for the user's task.

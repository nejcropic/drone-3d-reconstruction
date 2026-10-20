# Tello Gaussian / OptiTrack Capture & Reconstruction Project

> **Project handover / technical README**  
> **Last consolidated state:** 2026-09-02  
> **Original developer:** Jan Titan  
> **Current flight/capture branch:** `regulator_2_9_1_capture_150_images_y_down_200.py`  
> **Project root used in the lab:** `C:\Users\lakfe\Desktop\JT_DJTELLO`

---

## 0. TL;DR for the next person

This project controls a **DJI Tello** from Python while **OptiTrack/Motive** provides external 6-DoF pose feedback over **NatNet**. The current controller flies a continuous orbit around an object, keeps the drone/camera approximately pointed toward the object, captures images at angularly distributed viewpoints, logs the flight, and is intended to feed the resulting image set into **COLMAP -> Nerfstudio -> Gaussian Splatting / Splatfacto**.

The project is **not at the basic-hover stage anymore**.

The most recent verified branch is:

```text
regulator_2_9_1_capture_150_images_y_down_200.py
```

A latest verified run on **2026-08-26** completed:

```text
actual orbit progress:        360.3°
images requested:             150 / 150
images buffered:              150
JPEGs written:                150
missed capture points:        0
JPEG write failures:          0
XZ radial/path RMS error:     15.4 mm
XZ max radial/path error:     29.2 mm
tracking valid/invalid:       2482 / 0
maximum tracking gap:         12.9 ms
tracking health:              healthy
```

However the controller summary was still:

```text
CIRCLE_COMPLETE_NEEDS_TUNING
```

because **Y and yaw performance are not yet fully inside the chosen pass criteria**. The latest run had approximately:

```text
Y RMS error:        28.5 mm
Y max error:        53.0 mm
Y recovery events:  1
Yaw RMS error:      11.5°
Yaw max error:      17.2°
```

The flight controller still benefits from Y/yaw refinement, but the previously
missing reconstruction proof was completed on **2026-09-02**. The controlled
150-image capture `capture_20260826_172530` was processed successfully:

```text
COLMAP registered:       150 / 150 images
Nerfstudio method:       splatfacto
training iterations:     30,000 / 30,000
viewer:                  working at http://localhost:7007
visual result:           good / useful Gaussian Splatting reconstruction
```

The immediate engineering focus should therefore be:

1. preserve the current known-good `2.9.1` flight/capture branch;
2. clean up version/log naming and the NatNet shutdown race without changing flight behavior;
3. verify the **actual captured image resolution and image quality**;
4. preserve the successful processed dataset, Nerfstudio config and checkpoint;
5. evaluate the reconstruction quantitatively and compare future captures to this baseline;
6. improve Y/yaw only if reconstruction or safety metrics justify it;
7. calibrate the camera-to-rigid-body transform before using OptiTrack poses directly as camera poses.

> **DO NOT START FROM SCRATCH.** A large amount of Tello, NatNet, coordinate-frame, control, tracking-loss and orbit behavior has already been experimentally characterized.

---

# 1. Project goal

The intended end-to-end pipeline is:

```text
                    ┌──────────────────┐
                    │ OptiTrack cameras│
                    └────────┬─────────┘
                             │
                             v
                    ┌──────────────────┐
                    │ Motive / Rigid   │
                    │ Body tracking    │
                    └────────┬─────────┘
                             │ NatNet
                             v
              ┌────────────────────────────┐
              │ Python external controller │
              │ position / velocity / yaw  │
              └─────────────┬──────────────┘
                            │ RC commands
                            v
                    ┌──────────────────┐
                    │    DJI Tello     │
                    └──────┬─────┬─────┘
                           │     │
                    flight │     │ RGB video
                           │     v
                           │  ┌─────────────────────┐
                           │  │ angular image capture│
                           │  │ + pose metadata      │
                           │  └──────────┬──────────┘
                           │             │
                           └─────────────┤
                                         v
                              ┌────────────────────┐
                              │ COLMAP / Nerfstudio│
                              └─────────┬──────────┘
                                        v
                              ┌────────────────────┐
                              │ Gaussian Splatting │
                              │ / Splatfacto       │
                              └────────────────────┘
```

The project has two distinct technical goals:

### Flight/capture goal

Generate a reliable, repeatable set of overlapping views of an object while keeping the drone inside a known motion-capture volume and logging the actual trajectory.

### Reconstruction goal

Use those images to obtain a good camera registration and 3D reconstruction. Initially, COLMAP should be allowed to estimate the camera poses from the images. Later, calibrated OptiTrack camera poses can potentially be used directly or as priors.

---

# 2. Current project status

## 2.1 What is verified working

As of 2026-09-02, the following has been demonstrated:

- Tello connection and autonomous SDK flight;
- Tello RGB stream acquisition through `djitellopy`;
- OptiTrack rigid-body tracking in Motive;
- NatNet pose streaming into Python;
- loopback/unicast NatNet operation on the lab PC;
- pre-flight ground reference capture;
- post-takeoff stable air reference capture;
- filtered velocity estimation from OptiTrack positions;
- yaw extraction from rigid-body quaternion;
- empirical yaw-aware horizontal RC mapping;
- closed-loop X/Z hover and movement;
- closed-loop Y control;
- center-facing yaw control;
- continuous circular orbit;
- short tracking-dropout handling;
- safety abort and landing logic;
- per-cycle CSV/JSON flight logging;
- 150-view angular capture scheduling;
- RAM image buffering during flight;
- JPEG and metadata writing after landing;
- a completed 360° flight with 150/150 images written;
- a clean Windows laboratory environment for COLMAP/Nerfstudio/Splatfacto;
- COLMAP registration of all 150/150 controlled-orbit images;
- successful Nerfstudio preprocessing with `exhaustive` matching;
- a completed 30,000-iteration Splatfacto training run on the RTX 4080;
- a working local Viewer and a visually good Gaussian Splatting result.

## 2.2 What is not yet considered solved

The following should still be treated as open work:

- Y behavior is usable but still occasionally triggers recovery / exceeds the chosen strong criteria;
- yaw tracking still has roughly 10–17° errors during fast orbiting;
- the commanded nominal orbit speed does not match the observed physical orbit duration;
- current captured frame resolution must be checked carefully;
- camera-to-rigid-body extrinsics are not yet fully calibrated;
- reconstruction quality still needs a recorded visual/quantitative evaluation beyond the successful user inspection;
- NatNet shutdown produces a harmless-looking but real closed-socket thread exception after some runs;
- program/version labels in `2.9.1` still contain several `2.9.0` strings.

---

# 3. Source of truth and versioning policy

## 3.1 Current source of truth

The current active flight/capture script is:

```text
regulator_2_9_1_capture_150_images_y_down_200.py
```

Do **not** treat the old `HAND_ME_DOWN.md` statement that `2.6.17` is the newest controller as current. That document was correct when written, but development moved substantially further on 2026-08-26.

## 3.2 Never overwrite a known flight version

The working development convention is:

```text
working version
    ↓
copy to a new versioned file
    ↓
change one meaningful hypothesis
    ↓
fly
    ↓
inspect log
    ↓
decide whether to keep/revert
```

Example:

```text
regulator_2_9_1_...
        ↓
regulator_2_9_2_<single-purpose-name>.py
```

Do not silently edit an old file that corresponds to a recorded flight. Reproducibility matters more than having a tidy folder.

---

# 4. Hardware

## 4.1 Drone

- **DJI Tello**
- controlled from Python with `djitellopy`
- built-in onboard stabilization remains active
- built-in video stream provides reconstruction images

Important consequence:

> An external RC command of zero does **not** imply zero physical velocity.

The Tello's onboard controller, airflow, floor/VPS quality and momentum can still produce drift or continued vertical motion.

## 4.2 Motion capture

Known setup:

```text
System:        OptiTrack
Motive:        2.3.7 historically used
Rigid body:    historically TELLO_RB
Rigid body ID: 1
Markers:       4-marker rigid body in the later setup
```

A fifth marker was removed during development. If the rigid body is rebuilt, **do not assume that an old yaw offset or orientation convention remains valid**.

## 4.3 Reconstruction computers

Two reconstruction environments are now documented.

### Historical laptop environment

A known working Nerfstudio laptop environment was:

```text
GPU:                    RTX 3050 Laptop, 4 GB VRAM
Python:                 3.10.20
PyTorch:                2.1.2+cu118
CUDA toolkit / nvcc:    11.8 / 11.8.89
Nerfstudio:             1.1.5
gsplat:                 1.4.0
NumPy:                  1.26.4
COLMAP:                 4.1.1 CUDA
GPU compute capability: 8.6
```

Useful CUDA build environment used for `gsplat`:

```text
TORCH_CUDA_ARCH_LIST=8.6
MAX_JOBS=2
```

`ns-train splatfacto` was previously verified to run.

### Verified laboratory environment — 2026-09-02

The complete image-to-Gaussian pipeline now works on the laboratory computer:

```text
Computer/user:          C:\Users\lakfe
GPU:                    NVIDIA GeForce RTX 4080, 16 GB
NVIDIA driver:          591.86
Python:                 3.10.21
PyTorch:                2.1.2+cu118
PyTorch CUDA:           11.8
Conda CUDA toolkit:     11.8 / nvcc 11.8.89
System CUDA toolkit:    12.4 (not used to build the pinned PyTorch extensions)
Nerfstudio:             1.1.5
gsplat:                 1.4.0
nerfacc:                0.5.2
tiny-cuda-nn:           2.0, commit 749dd70c...
NumPy:                  1.26.4
COLMAP:                 4.1.1 CUDA, commit a0d785f
CMake:                  4.4.3
Ninja:                  1.13.2
Visual Studio / MSVC:   VS 2022 Community 17.8.3 / MSVC 19.38
GPU capability:         8.9
```

`nvidia-smi` reports CUDA 13.1 because that is the maximum API level supported
by the installed driver. The project intentionally uses the mutually compatible
PyTorch/CUDA 11.8 toolchain inside the Conda environment.

Required build settings for the RTX 4080 are:

```bat
set "CUDA_HOME=%CONDA_PREFIX%"
set "CUDA_PATH=%CONDA_PREFIX%"
set "TORCH_CUDA_ARCH_LIST=8.9"
set "TCNN_CUDA_ARCHITECTURES=89"
set "MAX_JOBS=2"
set "NVCC_PREPEND_FLAGS=-DWIN32_LEAN_AND_MEAN"
```

The RTX 3050 laptop remains useful for portability and debugging, while the
RTX 4080 laboratory computer is now the primary verified reconstruction system.

---

# 5. Software and repository layout

The exact directory tree should always be checked on the lab PC, but the project has used a structure roughly like:

```text
JT_DJTELLO/
│
├── NatNetClient.py
│
├── regulator_2_1_safe.py
├── regulator_2_2_hover.py
├── regulator_2_6_*.py
├── regulator_2_7_*.py
├── regulator_2_8_*.py
├── regulator_2_9_0_capture_150_images.py
├── regulator_2_9_1_capture_150_images_y_down_200.py   <-- current source of truth
│
├── airborne_tracking_hover_test.py
├── tello_vertical_drop_diagnostic.py
│
├── circle_tests/
│   ├── regulator_*.csv
│   └── regulator_*_summary.json
│
├── Slike/
│   └── capture_YYYYMMDD_HHMMSS/
│       ├── img_0001_angle_....jpg
│       ├── ...
│       ├── capture_metadata.csv
│       └── capture_session.json
│
├── nerfstudio_data/
│   └── capture_YYYYMMDD_HHMMSS/
│       ├── images/
│       ├── colmap/
│       └── transforms.json
│
├── outputs/
│   └── capture_YYYYMMDD_HHMMSS/splatfacto/<timestamp>/
│       ├── config.yml
│       └── nerfstudio_models/
│
├── HAND_ME_DOWN.md
└── .venv/
```

### Flight environment

The newest tests were run with:

```text
C:\Users\lakfe\Desktop\JT_DJTELLO\.venv\Scripts\python.exe
```

Do not recreate the working flight `.venv` unless necessary. First inspect it and save a dependency lock:

```powershell
.\.venv\Scripts\python.exe -m pip freeze > requirements-flight-lock.txt
```

At minimum the active code depends on:

- `djitellopy`
- `opencv-python` / `cv2` for capture
- the local `NatNetClient.py`
- Python standard-library modules

Do not invent exact package versions: record them from the working environment.

---

# 6. Motive / NatNet configuration

The known working lab-PC configuration is:

```text
server-ip:     127.0.0.1
client-ip:     127.0.0.1
transport:     unicast
rigid-body-id: 1
```

This was adopted after multicast produced:

```text
WinError 10013
```

Loopback + unicast solved that problem.

Typical startup output has included:

```text
NAT_CONNECT to Motive with 4 1 0 0
resetting requested version to 3 1 0 0 from 0 0 0 0
```

Do not change the network mode simply because multicast is more common in example NatNet code. Change it only if the lab topology actually changes.

---

# 7. Coordinate frames and the most important sign convention

A large amount of early debugging came from assuming that motion-capture axes mapped directly onto Tello body commands.

They do not.

Never assume:

```text
Motive X == Tello forward
Motive Z == Tello right
```

The current controller works primarily in the Motive world X/Z plane and then maps the requested world-frame horizontal velocity into Tello `left_right` and `forward_back` RC commands using an empirically identified 2x2 mapping rotated by the **current measured yaw**.

## 7.1 Current empirical horizontal mapping

Current constants in `2.9.1`:

```python
LR_COLUMN = (-0.000733, +0.001878)
FB_COLUMN = (+0.001707, +0.000238)
CALIBRATION_YAW = 0.0
```

Conceptually:

```text
[world vx]   [LRx  FBx] [RC_left_right]
[world vz] = [LRz  FBz] [RC_forward_back]
```

The matrix columns are rotated according to current yaw and then inverted to compute body-frame RC commands.

Do not change signs by intuition. If the rigid body is rebuilt or Motive axes are changed, revalidate with tiny isolated commands and measured OptiTrack deltas.

## 7.2 Current yaw convention

Current helper documentation states:

```text
yaw = 0°  -> nose approximately +world X
positive yaw -> heading rotates toward -world Z
```

An experimentally estimated Tello yaw relation used by the controller is approximately:

```text
-0.380 deg/s per yaw RC unit
```

The **negative sign is intentional and critical**.

A historical camera-versus-rigid-body yaw difference of roughly `-7.94°` was once observed, but this is **not a valid substitute for a current camera extrinsic calibration**.

---

# 8. Pose acquisition and filtering

The NatNet callback receives:

```text
rigid_body_id
position = (x, y, z)
rotation quaternion
tracking-valid flag
```

The active controller:

- ignores the wrong rigid-body ID;
- rejects non-finite positions/quaternions;
- derives yaw from the quaternion;
- tracks pose timestamps and sequence numbers;
- rejects suspiciously large instantaneous pose jumps;
- measures valid/invalid callback statistics;
- tracks pose age explicitly.

Important current constants:

```text
control rate:                  20 Hz
fresh-control pose age:        <= 80 ms
short tracking grace:          60 ms default
full pose timeout:             200 ms default
max velocity sample gap:       150 ms
XZ velocity LPF tau:           0.20 s
Y velocity LPF tau:            0.10 s
```

If the sample gap is too large, the velocity estimate is reset rather than calculating an enormous derivative from stale data.

---

# 9. Reference capture

There are two distinct references.

## 9.1 Ground reference

Before takeoff the drone must be stationary and well tracked.

Current behavior approximately requires:

```text
capture duration:       0.80 s
capture timeout:        5.0 s
max position range:     12 mm
max yaw range:          4°
minimum samples:        ~20
```

This defines the ground position used for:

- height relative to the floor/reference;
- horizontal geofence distance;
- takeoff monitoring.

## 9.2 Air reference

After `takeoff()`, the controller waits for a **quality post-takeoff stable window** rather than immediately freezing a noisy pose.

Current requirements include approximately:

```text
minimum settle time:       1.50 s
continuous stable window:  >= 0.50 s
vXZ:                       <= 0.060 m/s
|vY|:                      <= 0.030 m/s
yaw rate:                  <= 4°/s
XZ reference range:        <= 12 mm
Y reference range:         <= 10 mm
yaw reference range:       <= 2°
reference timeout:         8 s
```

There is deliberately **no urgent/bad-quality fallback reference**. If the Tello never becomes sufficiently stable, that flight should be treated as an invalid experiment rather than accepting a poor reference.

---

# 10. Controller architecture

## 10.1 Horizontal X/Z controller

The current CLI allows only `pd` mode.

Default gains:

```text
KpX = 0.50
KdX = 0.34
KpZ = 0.50
KdZ = 0.34
```

For hover:

```text
ux = KpX * ex - KdX * vx
uz = KpZ * ez - KdZ * vz
```

For a moving reference:

```text
ux = vx_ref + KpX * ex - KdX * (vx - vx_ref)
uz = vz_ref + KpZ * ez - KdZ * (vz - vz_ref)
```

Then:

1. requested world velocity is magnitude-limited;
2. the yaw-aware empirical 2x2 matrix is computed;
3. world velocity is mapped to Tello LR/FB RC;
4. RC amplitude is clamped;
5. slew-rate limiting is applied.

### Hover limits

```text
max horizontal world speed: 0.045 m/s
max horizontal RC:          15
RC slew:                     60 RC/s
```

### Circle limits

```text
max horizontal world speed: 0.10 m/s
max horizontal RC:          45
RC slew:                     100 RC/s
```

The code still contains a bounded/leaky bias estimator implementation inherited from experimental work, but the current CLI restricts the controller to `pd`. Treat PDBIAS as inactive/dead experimental infrastructure unless deliberately re-enabled in a new version.

## 10.2 Vertical Y controller

The current normal vertical controller is deliberately simple:

```text
eY = Y_reference - Y
uY = KpY * eY - KdY * vY
```

Current defaults:

```text
KpY:                0.65
KdY:                0.36
RC scale upward:    170
RC scale downward:  200      <-- 2.9.1 change
max UD up:          +20
max UD down:        -18
max requested down: 0.110 m/s
vertical slew:      60 RC/s
```

There is intentionally:

```text
no Y integral
no direction guard in normal control
no hard minimum-effective UD
```

The asymmetric effort-to-RC scale is intentional because the real Tello vertical actuator response is asymmetric.

### Why `2.9.1` changed downward scaling

An earlier `2.9.0` capture run used downward scale `300`. During the orbit the drone developed a fast descent and reached approximately:

```text
vY = -0.357 m/s
```

while recovery was already commanding upward authority, so the safety system aborted around 288° of the circle.

`2.9.1` reduced the downward effort scale to `200`, after which later flights completed the circle.

Do not restore `300` without a controlled experiment.

## 10.3 Vertical recovery / safety override

Normal Y control is not the only vertical behavior. There is separate safety recovery logic for:

- sustained fast descent;
- sustained unintended climb.

Representative thresholds include:

```text
fast descent trigger:          vY <= -0.22 m/s
fast descent confirm:          ~0.25 s
minimum observed drop:         45 mm
maximum recovery window:       ~0.45 s
```

The recovery path can command stronger authority than normal small hover corrections. If the drone keeps diverging despite the recovery command, the flight is aborted and landed.

## 10.4 Yaw controller

The yaw target is the orientation required to face the fixed circle center, optionally corrected by:

```text
--camera-yaw-offset-deg
```

Current default is `0.0°`.

Yaw control uses:

- wrapped yaw error;
- measured yaw rate;
- PD action;
- a feed-forward target yaw rate during the circle;
- empirical conversion from requested deg/s to yaw RC;
- minimum effective yaw RC;
- RC slew limiting;
- startup grace / activation hysteresis.

Current key values:

```text
yaw gain:                    -0.380 deg/s/RC
Kp yaw:                       0.60
Kd yaw:                       0.14
yaw-rate LPF tau:             0.20 s
max requested yaw rate:       22°/s
max yaw RC:                   60
minimum effective yaw RC:     5
yaw RC slew:                  80 RC/s
orbit target-rate LPF tau:    0.80 s
```

The `0.80 s` target-rate filter was introduced because feeding raw instantaneous orbit angular velocity into yaw produced unnecessary fast reaction to tracking/dynamic transients.

---

# 11. Current orbit design

## 11.1 Geometry

Default:

```text
radius:                  0.50 m
direction:               CW
nominal angular speed:   8°/s
ramp:                    1.5 s
```

If no explicit center is supplied, the center is placed automatically:

```text
center = air_reference_position + radius * heading_vector(air_reference_yaw)
```

In plain language:

> the code assumes the object/desired center is approximately 0.50 m in front of the Tello's initial post-takeoff heading.

If the physical object is not there, use a measured explicit center instead:

```text
--center-x <world_x> --center-z <world_z>
```

Both arguments must be supplied together.

## 11.2 Phase-free radial tracking

The current orbit deliberately does **not** chase a time-indexed desired angle.

Earlier work showed that phase chasing could make the controller aggressively accelerate simply because the drone was late relative to a mathematical schedule, even when it was geometrically on the circle.

Current approach:

1. calculate the drone's **actual polar angle** around the fixed center;
2. choose the nearest point on the ideal circle at that same angle;
3. use only radial position error;
4. use tangential reference velocity to continue moving around the object.

Conceptually:

```text
actual theta = atan2(z-center_z, x-center_x)

x_ref = center_x + R*cos(actual theta)
z_ref = center_z + R*sin(actual theta)

v_tangent = R * omega
```

This is much more suitable for capture than aggressively correcting schedule phase.

## 11.3 Important observed speed discrepancy

The code prints an expected circle time of roughly:

```text
360 / 8°/s + ramp correction ≈ 46 s
```

but recent real flights completed 360° in roughly:

```text
19.4–19.8 s
```

This is a **major observed model/actuator discrepancy**.

The capture scheduler remains valid because it uses **actual OptiTrack angular progress**, not elapsed time. However the discrepancy matters for:

- motion blur;
- battery/current behavior;
- yaw tracking demand;
- controller interpretation;
- reproducibility of nominal trajectory settings.

Do not assume `--circle-angular-speed-deg-s 8` means the drone physically moves at 8°/s. This should be calibrated if physical orbit speed matters.

---

# 12. Flight state machine in the current branch

The approximate sequence is:

```text
STARTUP
   │
   ├─ wait for fresh OptiTrack pose
   ├─ connect to Tello
   ├─ battery check
   ├─ operator confirmation
   ├─ initialize capture session
   │
   v
GROUND_CAPTURE
   │
   ├─ verify rigid body is stationary
   └─ save ground position/yaw
   │
   v
TAKEOFF
   │
   ├─ SDK takeoff()
   ├─ monitor pose during blocking takeoff
   └─ confirm airborne height
   │
   v
SETTLING
   │
   └─ wait for high-quality stable air reference
   │
   v
CONTROL_GRACE
   │
   ├─ XZ command = 0
   ├─ Y can stabilize
   └─ yaw can begin safe alignment
   │
   v
CENTER_ALIGN
   │
   ├─ hold starting XYZ
   └─ yaw toward circle center
   │
   v
CIRCLE
   │
   ├─ phase-free radial tracking
   ├─ tangential feed-forward
   ├─ center-facing yaw
   ├─ Y hold
   ├─ actual-angle capture scheduler
   └─ continuous safety checks
   │
   v
CIRCLE COMPLETE
   │
   ├─ send zero RC
   └─ return from controller
   │
   v
LANDING
   │
   ├─ zero RC
   ├─ SDK land()
   └─ verify with OptiTrack if possible
   │
   v
POST-FLIGHT
   ├─ stop stream
   ├─ save JPEGs + capture metadata
   ├─ save controller CSV/JSON
   └─ shutdown NatNet
```

---

# 13. Image capture system

The image system was deliberately designed as a **secondary subsystem**.

> A camera/capture failure must not disable or delay flight safety.

## 13.1 Current targets

```text
capture base directory:
C:\Users\lakfe\Desktop\JT_DJTELLO\Slike

target images:       150
minimum desired:     120
angular spacing:     360 / 150 = 2.4°
JPEG quality:        95
```

A unique per-flight folder is created:

```text
capture_YYYYMMDD_HHMMSS
```

Existing captures are never intentionally overwritten.

## 13.2 Capture scheduler

Capture points are based on **actual measured orbit progress**:

```text
0.0°
2.4°
4.8°
...
357.6°
```

If multiple angular thresholds are crossed during one 20 Hz control iteration, the code writes only one new frame and records the skipped slots as missed rather than duplicating the exact same frame under multiple filenames.

## 13.3 No disk I/O during the orbit

During flight the current branch:

1. reads the most recent Tello frame;
2. copies it into RAM;
3. stores associated metadata in RAM;
4. continues control immediately.

JPEG encoding/writing occurs **after landing**.

This avoids disk latency interfering with the 20 Hz control loop.

The code's conservative memory estimate assumes 150 raw `960x720x3` frames (~297 MiB), but the latest runtime reported an initial frame shape of:

```text
(300, 400, 3)
```

This discrepancy must be investigated. It is potentially more important for Gaussian Splatting quality than another small controller-gain adjustment.

### High-priority check

For the latest saved `img_*.jpg` files, inspect actual dimensions and confirm whether:

- the Tello stream is really only 400x300;
- a library path is resizing frames;
- the logged first frame is a temporary/preview representation;
- or the saved JPEGs are full resolution.

Do not assume 960x720 just because the memory estimate uses it.

## 13.4 Capture metadata

Each captured frame stores fields similar to:

```text
image_index
filename
capture_slot_index
scheduled_progress_deg
wall_clock_timestamp
flight_elapsed_s
circle_elapsed_s
actual_orbit_progress_deg
x_m
y_m
z_m
yaw_deg
radial_error_m
current_radius_m
target_radius_m
pose_age_ms
rc_lr
rc_fb
rc_ud
rc_yaw
e_yaw_deg
battery_start_percent
frame_height
frame_width
frame_channels
frame_bytes
write_success
write_error
```

This is already valuable for later pose/image association and data-quality auditing.

---

# 14. Safety architecture — do not remove this casually

The controller is intentionally conservative because a wrong sign, stale pose or tracking loss can rapidly turn into a physical flyaway.

Current safety layers include:

## 14.1 Battery

Default minimum:

```text
50 %
```

The latest successful run started around 54%.

## 14.2 Ground geofence

Default absolute horizontal distance from ground reference:

```text
1.25 m
```

## 14.3 Pre-circle start displacement

Default:

```text
0.18 m
```

## 14.4 Circle radial/path safety

Default:

```text
max path error:    0.18 m
max radial error:  0.18 m
```

## 14.5 Vertical safety

Defaults include:

```text
max displacement from air Y reference: 0.18 m
minimum airborne height:               0.28 m
max height:                            1.20 m default
```

Recent known tests intentionally used:

```text
--max-height 1.45
```

Do not copy that override into a different room without checking physical clearance.

## 14.6 Yaw safety

Default maximum center-facing yaw target error:

```text
25°
```

## 14.7 Tracking safety

Three time scales matter:

```text
fresh pose:       ~80 ms
short grace:      ~60 ms
hard pose timeout: 200 ms default
```

A very brief invalid Motive frame no longer immediately destroys controller state.

During the short grace window:

- no new control command is calculated;
- no new active RC command is sent;
- the previous Tello RC command may remain in effect briefly.

If loss persists beyond the grace window:

- zero RC is sent;
- filter/controller state is reset;
- tracking pause is recorded.

If the pose remains stale to the hard timeout:

- the flight aborts;
- landing is initiated.

## 14.8 User abort / exceptions

`Ctrl+C` is handled as a controlled abort path. Exceptions also go through landing/cleanup rather than simply exiting the Python process.

## 14.9 Landing

The current code attempts landing up to two times and uses OptiTrack height as an additional confirmation when available.

A zero-RC sequence is sent before `land()`.

---

# 15. Pre-flight checklist

Before every powered flight:

- [ ] Motive is running and the correct rigid body is visible.
- [ ] Rigid body ID is still `1`, or the CLI argument is updated deliberately.
- [ ] Marker arrangement has not changed since yaw/mapping validation.
- [ ] NatNet streaming is enabled.
- [ ] Python receives fresh pose before connecting to/launching the Tello.
- [ ] Tello battery is comfortably above the configured minimum.
- [ ] Propellers are undamaged and unobstructed.
- [ ] Floor below the Tello is textured/stable enough for its onboard VPS.
- [ ] The entire 1.25 m geofence and 0.5 m orbit are physically clear.
- [ ] The reconstruction object is at the intended center.
- [ ] If using AUTO center, the object is approximately the configured radius in front of the initial yaw.
- [ ] `Slike/` and `circle_tests/` have sufficient disk space.
- [ ] A person is ready to intervene physically if required.
- [ ] Only one meaningful controller change is under test.
- [ ] The exact script filename and CLI arguments are recorded before launch.

---

# 16. Known working launch command

A latest successful run was started from PowerShell with:

```powershell
& c:/Users/lakfe/Desktop/JT_DJTELLO/.venv/Scripts/python.exe `
  c:/Users/lakfe/Desktop/JT_DJTELLO/regulator_2_9_1_capture_150_images_y_down_200.py `
  --max-height 1.45
```

Equivalent from inside the project directory:

```powershell
.\.venv\Scripts\python.exe .\regulator_2_9_1_capture_150_images_y_down_200.py --max-height 1.45
```

Again: `1.45 m` is a **tested override**, not a universal recommendation.

Useful current defaults:

| Parameter | Default |
|---|---:|
| `--server-ip` | `127.0.0.1` |
| `--client-ip` | `127.0.0.1` |
| transport | unicast |
| `--rigid-body-id` | `1` |
| `--kp-x` / `--kp-z` | `0.50 / 0.50` |
| `--kd-x` / `--kd-z` | `0.34 / 0.34` |
| hover max world speed | `0.045 m/s` |
| hover max horizontal RC | `15` |
| circle radius | `0.50 m` |
| nominal circle angular speed | `8°/s` |
| circle max world speed | `0.10 m/s` |
| circle max horizontal RC | `45` |
| direction | `cw` |
| `KpY / KdY` | `0.65 / 0.36` |
| up/down effort scale | `170 / 200` |
| max UD | `+20 / -18` |
| settle | `1.50 s` |
| battery minimum | `50%` |
| pose timeout | `0.20 s` |
| short tracking grace | `0.060 s` |
| absolute XZ geofence | `1.25 m` |
| air Y displacement | `0.18 m` |
| default max height | `1.20 m` |
| max flight duration | `90 s` |

---

# 17. Output files

## 17.1 Flight-control outputs

By default:

```text
JT_DJTELLO\circle_tests\
```

The controller saves:

```text
*.csv
*_summary.json
```

The CSV contains cycle-by-cycle controller data such as pose, references, velocity, errors, P/D terms, raw/final RC, saturation flags and safety state.

The JSON contains summarized metrics and metadata.

## 17.2 Capture outputs

Per-flight:

```text
JT_DJTELLO\Slike\capture_YYYYMMDD_HHMMSS\
```

Contains:

```text
img_*.jpg
capture_metadata.csv
capture_session.json
```

Capture files are also saved after a safety abort whenever possible, so an incomplete flight can still be useful for diagnosis.

---

# 18. Latest verified flight results

## 18.1 Latest successful `2.9.1` run

Run started with `--max-height 1.45`, battery approximately 54%.

Capture result:

```text
progress:                 360.3°
requested capture points: 150 / 150
frames buffered:          150
JPEG written:             150
missed:                   0
write failures:           0
result:                   TARGET ACHIEVED
```

Controller result:

```text
flight:                   COMPLETED
classification:           CIRCLE_COMPLETE_NEEDS_TUNING
active circle time:       19.43 s
samples:                  386
radius:                   0.500 m
RMS radial/path error:    15.4 mm
max radial/path error:    29.2 mm
final XZ error:           0.6 mm
horizontal saturation:    0.0 %
tracking invalid frames:  0
tracking max gap:         12.9 ms
tracking healthy:         YES
```

Vertical:

```text
RMS eY:                   28.5 mm
max |eY|:                 53.0 mm
final eY:                 -23.4 mm
RMS vY:                   0.028 m/s
max UD:                   +4 / -18
recovery events:          1
```

Yaw:

```text
RMS yaw error:            11.5°
max yaw error:            17.2°
max measured yaw rate:    37.5°/s
max yaw RC:               49
```

Interpretation:

- **XZ geometry is already very good** for a 0.5 m orbit.
- Tracking was excellent in this run.
- Image-count objective was fully achieved.
- Current controller classification fails mainly because Y/yaw thresholds are stricter than the achieved behavior.

## 18.2 Previous completed `2.9.1` run

Another run completed approximately:

```text
360.9°
149 JPEG images
1 missed capture point
RMS path/radial error: 18.7 mm
max path/radial error: 43.6 mm
max yaw error: 16.2°
```

It had 20 invalid tracking callbacks and therefore did not satisfy the controller's tracking-health criterion, although the physical orbit completed.

## 18.3 Important failed `2.9.0` run

With downward Y effort scale `300`:

```text
progress before abort:  ~288.3°
frames saved:           121
missed captures:        0
fast descent:           approximately -0.357 m/s
result:                 SAFETY_ABORT
```

The flight still saved enough images to exceed the minimum desired count of 120, demonstrating that post-abort capture persistence worked correctly.

## 18.4 Verified reconstruction result — 2026-09-02

The controlled capture used for the first fully verified laboratory run was:

```text
C:\Users\lakfe\Desktop\JT_DJTELLO\Slike\capture_20260826_172530
```

Processing output:

```text
C:\Users\lakfe\Desktop\JT_DJTELLO\nerfstudio_data\capture_20260826_172530
```

Verified preprocessing result:

```text
input images:             150
COLMAP registered:        150 / 150
matching method:          exhaustive
camera type:              perspective / COLMAP OPENCV model
transforms.json:           created successfully
```

Training completed with:

```text
method:                   splatfacto
iterations:               30,000 / 30,000
GPU:                      RTX 4080
final speed:              approximately 10.6 ms/step
viewer:                   working on localhost:7007
visual assessment:        good reconstruction; Gaussian Splatting works
```

Saved model:

```text
Config:
C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\capture_20260826_172530\splatfacto\2026-09-02_155116\config.yml

Checkpoints:
C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\capture_20260826_172530\splatfacto\2026-09-02_155116\nerfstudio_models
```

After training completed, `Ctrl+C` produced a `KeyboardInterrupt` inside
`Trainer._train_complete_viewer()` / `time.sleep(0.01)`. This only stopped the
post-training Viewer loop. It did **not** invalidate the completed training or
saved checkpoint.

This result replaces the earlier uncertainty about whether the controlled
150-image orbit was reconstructable. It also provides a strong contrast to the
historical manual dataset, where COLMAP registered only 2/62 images.

---

# 19. Controller version history — important milestones

This is not every file; it is the conceptual progression.

| Version / script | Purpose / lesson |
|---|---|
| `regulator_2_1_safe.py` | Early safe external-control foundation. |
| `regulator_2_2_hover.py` | Early hover; exposed large height bias and lateral drift. |
| `2.6.3` / `2.6.5` yaw tests | Established that yaw sign/gain could not be assumed from SDK convention. |
| `regulator_2_6_6_dynamic_yaw.py` | Used empirical yaw gain around `-0.380 deg/s/RC`; no yaw integral. |
| `regulator_2_6_17_step.py` | Mature 2.6-era step/return logic with extensive safety/logging; old handoff stopped here. |
| later `2.6.19–2.6.22` donors | Reference/safety/yaw/Y logic later reused by cleaner branches. |
| `regulator_2_7_0_xz_hover.py` | Deliberately isolated clean XZ hover from step/return heuristics. |
| `2.7.1.x_y_hover.py` | Froze XZ and isolated Y PD tuning. `2.7.1.3` became Y donor with `KdY=0.36`. |
| `regulator_2_8_0_circle_center_yaw.py` | First continuous circle + center-facing yaw generation. |
| `2.8.1` | Faster/larger orbit experiment; showed time-phase chasing was not useful for capture. |
| `2.8.2_capture_orbit_center_yaw.py` | Moved to phase-free, radial capture orbit. |
| `2.8.3_capture_orbit_yaw_actual_rate.py` | Actual orbit-rate yaw feed-forward; achieved reliable 360° behavior. |
| `2.8.4*` | Yaw/capture orbit experiments, including constant-yaw / 90° diagnostic variants. |
| `2.8.5_capture_orbit_smooth_yaw.py` | Smoothed actual orbit-rate yaw target with ~0.8 s LPF. |
| `2.8.6_capture_orbit_tracking_grace.py` | Added short tracking grace for brief Motive invalid frames. |
| `2.9.0_capture_150_images.py` | Froze 2.8.6 flight logic and added 150-image actual-angle capture + RAM buffer. |
| `2.9.1_capture_150_images_y_down_200.py` | Reduced downward Y scale from 300 to 200 after fast-descent abort; latest verified branch. |

Do not infer that a numerically newer file is better without checking its flight log. The table above reflects known experimental intent, not a blanket quality ranking.

---

# 20. Important historical experiments and lessons

## 20.1 Tello onboard hover baseline

A diagnostic hover without external nonzero RC showed that the Tello itself can drift in height and position.

Representative historical observation:

```text
takeoff height:       ~0.69 m
settled radius error: ~0.026–0.035 m
height over ~6 s:     rose toward ~0.86 m
horizontal drift:     one coordinate ~1.79 -> 1.90 m
occasional OptiTrack LOST frames
yaw drift:            ~+3° to +5.6°
```

Lesson:

> The external controller is controlling a system that already has internal stabilization. Treat RC input more like a velocity/intention command than a direct motor command.

## 20.2 Vertical pulse diagnostic

Historical test:

```text
RC UD = 0 for ~4 s:
height around 0.78 m
natural change ~ -0.041 m

UD = +15 for 1 s:
height increase ~ +0.089 m

after releasing command:
continued rising toward ~0.894 m
```

Lesson:

- vertical response has delay/momentum;
- simple high-gain P can oscillate;
- measured velocity feedback is useful;
- actuator scaling must be empirical.

## 20.3 Early COLMAP failure

Historical manual/open-loop dataset:

```text
captured images:             62
quality-filter accepted:     52 / 62
quality threshold:           50
COLMAP registered:           only 2 / 62
```

This is one of the most important reconstruction lessons in the project.

**Do not respond to poor COLMAP registration by merely lowering an image-quality threshold.**

Possible causes identified:

- weak/sparse texture;
- repeated/ambiguous features;
- problematic object geometry;
- changing background;
- motion blur;
- lighting variation;
- insufficient image overlap;
- inconsistent viewpoints.

Debug registration by inspecting:

```text
feature counts
pair matching
geometric verification
registered-image graph
actual image overlap
blur / exposure
background consistency
```

52 images passing a blur/quality heuristic does not mean the dataset is geometrically reconstructable.

---

# 21. Known bugs and technical debt

## 21.1 Version-label mismatch in `2.9.1`

The filename and `PROGRAM_VERSION` identify `2.9.1`, but several strings still say `2.9.0`, including startup/summary descriptions and output filename stem (`regulator_290_...`).

This should be fixed in a **non-control cleanup revision** so logs cannot be misidentified.

Do not combine this cleanup with gain changes.

## 21.2 NatNet shutdown race — WinError 10038

After otherwise successful flights, the console has shown:

```text
shutdown called
Exception in thread Thread-2 (__command_thread_function)
...
OSError: [WinError 10038] An operation was attempted on something that is not a socket
```

The stack indicates the NatNet keep-alive thread is trying to `sendto()` after its socket was closed.

The flight, landing, capture write and final summary can still complete, so this appears to be a cleanup/thread-shutdown race rather than an in-flight controller failure.

Fix direction:

- inspect `NatNetClient.shutdown()` ordering;
- stop/join the command/keepalive thread before closing its socket;
- or make the keepalive loop exit cleanly when shutdown begins / socket becomes invalid.

Do not mask the exception without fixing the lifecycle race.

## 21.3 Image-resolution uncertainty

Latest stream startup printed:

```text
frame shape=(300, 400, 3)
```

The capture memory estimate assumes `960x720x3`.

Before spending significant time on GS tuning, inspect the actual saved JPEG dimensions and Tello stream path.

## 21.4 Nominal-vs-actual circle speed mismatch

Nominal config suggests roughly 45–46 s per orbit. Actual runs are around 19–20 s.

Possible areas to inspect:

- empirical LR/FB mapping units;
- moving-reference feed-forward semantics;
- Tello RC-to-velocity relationship at circle commands;
- whether the intended `R*omega` is being interpreted consistently with the empirical mapping.

Do not “fix” this until image blur/yaw/reconstruction evidence says slower flight is needed; the current actual-angle capture scheduler already produces good spatial coverage.

## 21.5 Camera extrinsics not solved

OptiTrack tracks the rigid body, **not the camera optical center**.

A proper pose relation is:

```text
T_world_camera = T_world_rigidbody * T_rigidbody_camera
```

`T_rigidbody_camera` needs both:

```text
rotation
translation
```

A single historical yaw offset is not enough.

---

# 22. Reconstruction workflow

The recommended immediate approach is still the simpler one.

## Path A — OptiTrack improves capture, COLMAP estimates camera poses

```text
OptiTrack closed-loop flight
        ↓
150 image capture
        ↓
image quality / overlap inspection
        ↓
COLMAP feature extraction + matching + registration
        ↓
Nerfstudio processed dataset
        ↓
Splatfacto / Gaussian Splatting
```

Verified laboratory workflow for the successful controlled capture:

```bat
conda activate nerfstudio
ns-process-data images --data "C:\Users\lakfe\Desktop\JT_DJTELLO\Slike\capture_20260826_172530" --output-dir "C:\Users\lakfe\Desktop\JT_DJTELLO\nerfstudio_data\capture_20260826_172530" --matching-method exhaustive --camera-type perspective
cd /d "C:\Users\lakfe\Desktop\JT_DJTELLO"
ns-train splatfacto --data "C:\Users\lakfe\Desktop\JT_DJTELLO\nerfstudio_data\capture_20260826_172530"
```

This run resolved the previous key reconstruction question:

> **COLMAP registered all 150/150 images and Splatfacto produced a good working reconstruction.**

Use this capture, processed dataset and saved checkpoint as the new baseline
against the old failure of only 2/62 registered images. Future reconstruction
work should measure visual quality, artifacts and repeatability rather than
merely proving that the software launches.

### Laboratory setup and compatibility notes — 2026-09-02

The reconstruction environment is a separate Conda environment named
`nerfstudio`; it is not the flight-control `.venv`.

Important installation decisions:

- Python 3.10 was used instead of repairing the inconsistent old `egauss` environment;
- PyTorch was pinned to `2.1.2+cu118`, matching the Conda CUDA 11.8 toolkit;
- `tiny-cuda-nn` was built from commit `749dd70c...` with
  `--no-build-isolation` because Pip's isolated build lacked `pkg_resources`
  and `torch`;
- Nerfstudio was pinned to 1.1.5, which installed `gsplat==1.4.0` and
  `nerfacc==0.5.2`;
- FFmpeg was installed from `conda-forge`, because `ns-process-data` requires
  the executable even for an image-directory input;
- `pip check` reported `No broken requirements found`.

The exact tiny-cuda-nn installation command was:

```bat
python -m pip install "setuptools==69.5.1" wheel
python -m pip install --no-build-isolation "git+https://github.com/NVlabs/tiny-cuda-nn.git@749dd70c5afc5a9dadb85e5652ed65d55e0ba187#subdirectory=bindings/torch"
```

COLMAP is stored at:

```text
C:\Users\lakfe\Tools\colmap-x64-windows-cuda
```

Persistent access inside the Conda environment is provided by:

```text
C:\Users\lakfe\.conda\envs\nerfstudio\Scripts\colmap.bat
```

with contents:

```bat
@echo off
call "C:\Users\lakfe\Tools\colmap-x64-windows-cuda\COLMAP.bat" %*
```

Nerfstudio 1.1.5 and COLMAP 4.1.1 need a two-string compatibility patch in:

```text
%CONDA_PREFIX%\Lib\site-packages\nerfstudio\process_data\colmap_utils.py
```

```text
--SiftExtraction.use_gpu  -> --FeatureExtraction.use_gpu
--SiftMatching.use_gpu    -> --FeatureMatching.use_gpu
```

Without it, COLMAP exits before feature extraction with `unrecognised option`.
Reapply the patch if Nerfstudio is reinstalled and overwrites the file.

Before the first CUDA build/training in a new terminal, load MSVC:

```bat
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
```

To reopen the completed model later:

```bat
conda activate nerfstudio
ns-viewer --load-config "C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\capture_20260826_172530\splatfacto\2026-09-02_155116\config.yml"
```

## Path B — OptiTrack-derived camera poses

Only after camera extrinsics are calibrated:

```text
OptiTrack rigid-body pose
          +
rigid-body -> camera extrinsic
          ↓
world camera pose for each image
          ↓
custom Nerfstudio transforms / pose priors
```

Potential advantages:

- less dependence on feature-only pose estimation;
- known metric trajectory;
- better debugging of COLMAP failures.

But wrong extrinsics can be worse than allowing COLMAP to estimate poses, so do not rush this step.

---

# 23. Recommended next steps, in priority order

## P0 — preserve the current successful baseline

1. Copy/backup `regulator_2_9_1_capture_150_images_y_down_200.py`.
2. Keep the latest successful controller CSV/JSON and the `150/150` capture together.
3. Record the exact Motive rigid-body configuration and camera/marker photos if possible.
4. Export `pip freeze` for the flight environment.

## P1 — preserve and evaluate the successful reconstruction baseline

Completed on 2026-09-02:

1. COLMAP/Nerfstudio preprocessing succeeded.
2. COLMAP registered 150/150 images.
3. Splatfacto completed 30,000/30,000 iterations.
4. The local Viewer worked and the Gaussian reconstruction looked good.

Next:

1. Preserve the exact `config.yml`, checkpoint directory and processed dataset.
2. Record actual JPEG dimensions and representative input images.
3. Save screenshots or a rendered camera path from the successful model.
4. Document floaters, holes, background contamination and weak viewpoints.
5. Compare later captures to this exact baseline before changing the controller.

The result demonstrates that the current flight/capture quality is already
sufficient for a useful reconstruction. Further controller tuning should now be
justified by a specific reconstruction or safety defect.

## P2 — non-control cleanup

In a new revision, with zero intended flight-law changes:

- change all stale `2.9.0` banners/stems/descriptions to `2.9.1` or a new cleanup version;
- fix NatNet shutdown ordering / keepalive thread race;
- improve version metadata saved into capture session and controller summary;
- record frame resolution directly in the session summary.

## P3 — decide whether actual orbit speed must be reduced

Use image evidence.

If images are sharp and COLMAP overlap is good, the ~19 s real orbit may be acceptable.

If blur/yaw lag harms reconstruction, calibrate the relationship between nominal tangential command and actual angular speed, then reduce physical orbit speed deliberately.

## P4 — refine yaw

Current geometry is good, but yaw max error around 16–17° is above the basic 15° criterion.

Before changing gains:

1. verify current rigid-body yaw convention;
2. calibrate camera yaw direction relative to rigid body;
3. plot target yaw, measured yaw, yaw rate and RC vs actual orbit angle;
4. determine whether the error is mostly constant phase lag or oscillation;
5. only then adjust FF/PD/filter parameters.

## P5 — refine Y if needed

Latest Y is close to the current basic criteria but has occasional recovery / max error just above threshold.

Do not add integral automatically.

First compare several repeated runs with the same `170/200` scaling. Separate:

- random Tello disturbances;
- systematic height bias;
- over-damped/under-damped response;
- bad floor/VPS behavior;
- vertical effect coupled to aggressive horizontal flight.

## P6 — camera-to-rigid-body calibration

Once the image-only pipeline works, estimate `T_rigidbody_camera` and test whether OptiTrack-derived poses improve robustness.

---

# 24. Experimental development rules

For every new flight revision:

1. State the hypothesis in one sentence.
2. Copy the last known-good file.
3. Change one meaningful control idea.
4. Do not relax safety thresholds just to force completion.
5. Record the exact command line.
6. Record battery, rigid-body ID and physical setup.
7. Fly.
8. Keep the raw log.
9. Compare quantitative metrics against the previous run.
10. Decide whether the hypothesis was supported.

Bad experiment:

```text
change Kp
change Kd
change yaw sign
change reference capture
change tracking timeout
change circle speed
fly once
```

Good experiment:

```text
Hypothesis: reducing downward Y actuator scale from 300 to 200
will prevent fast-descent overshoot without degrading height hold.

Change only that actuator scaling.
Fly repeated tests.
Compare Y error / vY / recovery / completion.
```

This is essentially how `2.9.1` should be interpreted.

---

# 25. Troubleshooting

## No OptiTrack pose before takeoff

Check:

```text
Motive streaming enabled?
rigid body tracked and valid?
rigid body ID still 1?
server/client both 127.0.0.1?
unicast enabled?
NatNetClient version compatible?
```

Do not bypass `wait_for_fresh_pose()` to make the drone take off.

## Multicast gives WinError 10013

Use the known working setup:

```text
127.0.0.1 -> 127.0.0.1
unicast
```

## Reference capture times out

Likely causes:

- Tello still drifting after takeoff;
- unstable floor/VPS behavior;
- marker jitter/occlusion;
- too much yaw motion;
- poor tracking.

Do not immediately widen all thresholds. First inspect live velocity/ranges.

## Circle moves in the wrong direction or mapping appears rotated

Stop. Do not compensate by randomly flipping signs.

Re-run tiny isolated body commands and measure world deltas. Verify rigid-body coordinate definition and yaw zero.

## Drone loses tracking briefly

`2.8.6+` should tolerate very short dropouts. If dropout exceeds the grace interval, expect zero RC/reset. Sustained loss should abort.

If it continues blind for a long time, the safety path is broken and the issue is high priority.

## Fast vertical descent

Do not simply increase upward gain. Inspect:

```text
vY
Y error
UD command
vertical saturation
recovery activation
recent horizontal acceleration
floor/VPS conditions
```

The historical `down scale 300` failure is a concrete warning against aggressive vertical authority.

## Images save but COLMAP registers almost nothing

Do not blame only the blur threshold.

Inspect:

- actual resolution;
- feature count/image;
- image overlap;
- object texture;
- background stability;
- motion blur;
- lighting;
- pairwise matching;
- geometric verification.

---

# 26. Definition of done

The project should be considered complete only at multiple levels.

## Level A — safe flight

- repeatable takeoff/reference acquisition;
- no uncontrolled motion;
- tracking-loss safety works;
- geofence/height safety works;
- controlled landing works;
- no recurring unexplained safety aborts.

## Level B — controlled capture

- full 360° orbit completes repeatedly;
- object remains correctly framed;
- image count and angular coverage are sufficient;
- capture does not interfere with control;
- image/pose metadata are saved reliably;
- image resolution and sharpness are verified.

## Level C — reconstruction

- COLMAP registers a large, coherent subset of the orbit rather than only isolated pairs;
- Nerfstudio preprocessing succeeds reproducibly;
- Splatfacto/Gaussian Splatting produces a visually useful 3D reconstruction;
- reconstruction quality is evaluated, not merely “training finished”.

**Status on 2026-09-02:** the baseline Level C pipeline is achieved: 150/150
images registered, preprocessing succeeded, training finished and the user
confirmed a good visual result. A more formal artifact/novel-view evaluation is
still recommended before claiming final research-quality reconstruction.

## Level D — pose-aware pipeline (optional/advanced)

- camera intrinsics are known/validated;
- rigid-body-to-camera extrinsics are calibrated;
- capture timestamps/poses are synchronized well enough;
- OptiTrack camera poses can be transformed into the reconstruction convention and validated against visual geometry.

---

# 27. First-day takeover plan

If you are taking over this project, do this in order:

### Hour 1 — understand, do not code

Read:

```text
this README
regulator_2_9_1_capture_150_images_y_down_200.py
latest successful controller summary JSON
latest capture_session.json
latest capture_metadata.csv
```

### Hour 2 — reproduce the software state

- inspect `.venv` and save `pip freeze`;
- verify Motive/NatNet loopback/unicast;
- verify rigid-body ID and marker geometry;
- do **not** modify controller gains.

### Hour 3 — inspect the latest dataset

- count the images;
- inspect dimensions;
- scan the orbit as a contact sheet/video sequence;
- look for blur, exposure shifts, missing object views and repeated frames.

### Next — inspect the existing reconstruction before flying again

Open the saved model and document:

```text
camera trajectory quality
object completeness
floaters and background contamination
holes or weak angular sectors
representative viewer screenshots/render
actual JPEG dimensions
```

The registration and Splatfacto baseline are already proven. Only after the
visual assessment decide whether the next experiment should target:

```text
flight speed
Y control
yaw control
camera resolution
lighting/texture
camera extrinsics
```

---

# 28. Final warning for the next developer

The main trap in this project is to see a complex controller and decide to rewrite it into something cleaner before understanding the experiments that produced it.

Do not do that first.

The current system already contains experimentally motivated solutions for:

- Tello onboard drift;
- world/body frame mismatch;
- yaw sign mismatch;
- stable reference capture;
- derivative filtering;
- actuator asymmetry;
- brief OptiTrack invalid frames;
- hard tracking timeout;
- radial orbit tracking;
- center-facing yaw;
- non-blocking image capture;
- safety landing;
- quantitative run logging.

A cleaner architecture can come later. The immediate value is in preserving the **known-good physical behavior and its experimental evidence**.

When uncertain, prefer:

```text
measure -> log -> compare -> change one thing
```

over:

```text
assume -> refactor -> fly
```

---

## Quick current-state footer

```text
Current baseline:  regulator_2_9_1_capture_150_images_y_down_200.py
Known best capture: 150/150 JPEG, 0 missed, full 360.3°
Known best XZ:       ~15.4 mm RMS radial/path error
Reconstruction:      150/150 COLMAP, Splatfacto 30k/30k, good working result
Saved config:         outputs\capture_20260826_172530\splatfacto\2026-09-02_155116\config.yml
Current weak points: Y recovery/max error, yaw lag, formal reconstruction evaluation
Next proof needed:   repeatability and quantified visual-quality comparison
Critical cleanup:    version labels + NatNet shutdown race
```

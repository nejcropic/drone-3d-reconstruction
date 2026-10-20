# AI Handoff — Filtering, Pose Quality, Signal Processing and Data Quality

> **Mode:** context ingestion only  
> This file covers two different meanings of “filtering” in the project:  
> **A. control-signal / pose filtering** and **B. image/dataset quality filtering**.  
> Do not conflate them.

---

# 1. Why filtering matters in this project

The external controller derives velocity and yaw rate from OptiTrack measurements and uses them in derivative terms. Raw differentiation is noisy, and Motive can occasionally produce short invalid/dropout events.

At the same time, the reconstruction pipeline has historically used image-quality heuristics such as blur/quality thresholds. Those heuristics are useful but do **not** determine whether COLMAP can geometrically register the dataset.

These are separate filtering problems:

```text
control filtering
    = make pose-derived state estimates stable enough for feedback

image quality filtering
    = reject obviously poor images

COLMAP registration quality
    = geometric feature/matching problem, not equivalent to either filter above
```

---

# 2. Pose validity and freshness model

The current controller maintains:

- current valid pose;
- last valid pose;
- pose sequence;
- last packet time;
- last valid time;
- valid/invalid callback counts;
- rejected position-jump count;
- maximum valid gap;
- maximum control-phase gap.

Typical relevant constants:

```text
FRESH_CONTROL_POSE_AGE       = 0.080 s
SHORT_TRACKING_GRACE_DEFAULT = 0.060 s
pose timeout default         = 0.20 s
MAX_POSE_STEP                = 0.100 m
MAX_POSE_STEP_INTERVAL       = 0.050 s
```

Interpretation:

- <= 80 ms old pose can be considered fresh for active control;
- a very short unavailable interval up to roughly 60 ms can be tolerated without immediately resetting everything;
- a long stale interval around 200 ms is unacceptable and triggers safety abort;
- an implausibly large position jump over a very short interval is rejected as invalid.

These values came from trying to distinguish real physical motion from tracking glitches.

---

# 3. Velocity estimation

Velocity is estimated from consecutive OptiTrack position samples.

Raw measured velocity is approximately:

```text
v_measured = (p_k - p_{k-1}) / dt
```

The current controller applies first-order low-pass filtering with different time constants for horizontal and vertical components.

Current values:

```text
VELOCITY_FILTER_TAU_XZ = 0.20 s
VELOCITY_FILTER_TAU_Y  = 0.10 s
MAX_VELOCITY_SAMPLE_GAP = 0.15 s
```

The update form is effectively:

```text
alpha = dt / (tau + dt)
v_filtered = v_previous + alpha * (v_measured - v_previous)
```

with `tau=0.20 s` for X/Z and `tau=0.10 s` for Y.

If the sample gap exceeds the allowed interval, the estimator resets rather than differentiating over an unreliable discontinuity.

## Why X/Z and Y use different tau

The vertical controller needed faster damping response, while horizontal velocity could tolerate more smoothing.

The current branch therefore deliberately uses:

```text
XZ: slower / smoother derivative estimate
Y:  faster derivative estimate
```

Do not equalize them just for symmetry unless experimental data supports it.

---

# 4. Yaw-rate filtering

Yaw is extracted from the rigid-body quaternion and angular differences are wrapped across ±180° before rate estimation.

Relevant current values:

```text
YAW_RATE_FILTER_TAU = 0.20 s
MAX_YAW_RATE_SAMPLE_GAP = 0.15 s
```

The wrapped yaw-rate estimate is then low-pass filtered.

This is important because naive subtraction around `+179° -> -179°` would otherwise create a false huge angular velocity.

---

# 5. Orbit-rate feed-forward filtering

The center-facing yaw target is moving during the orbit.

A major 2.8.5 design decision was to avoid feeding the raw instantaneous measured orbit angular rate directly into yaw control.

Current filter:

```text
CIRCLE_YAW_TARGET_RATE_FILTER_TAU = 0.80 s
```

The raw target-rate estimate comes from actual radial position and velocity around the circle center, approximately using:

```text
theta_dot = (r_x * v_z - r_z * v_x) / |r|^2
```

Then the corresponding yaw target-rate is low-pass filtered before entering the yaw PD + feed-forward law.

## Why 0.80 s exists

Earlier yaw behavior reacted too strongly to:

- instantaneous XZ accelerations;
- short tracking resets;
- noisy angular-rate estimates.

The longer filter smooths those transients while still adapting to the average orbit speed.

Do not reduce this tau merely to make target tracking “faster” without checking whether the result becomes noisier or more oscillatory.

---

# 6. Stable-reference filtering is not a simple low-pass filter

Ground and air reference capture use **quality gating**, not just signal smoothing.

A reference is accepted only if the drone remains inside bounded position/velocity/yaw ranges for a continuous window.

Representative air-reference criteria:

```text
minimum settle time:             1.50 s
continuous stable window:        >= 0.50 s
max horizontal speed:            0.060 m/s
max vertical speed:              0.030 m/s
max yaw rate:                    4 deg/s
max recent X/Z span:             12 mm
max recent Y span:               10 mm
max recent yaw span:             2 deg
```

If stability is lost, the stable sample window is reset.

This prevents a “filtered but moving” state from being accepted as a stationary reference.

Important principle:

> **A smooth signal is not necessarily a valid reference.**

---

# 7. Tracking-loss behavior and filter resets

The current 2.8.6-derived logic distinguishes three situations.

## A. Fresh pose

Normal filter/controller update.

## B. Very short dropout

If tracking is unavailable only inside the short grace window:

- do not compute a new control action from stale pose;
- do not send a new active command;
- briefly leave the last Tello command untouched;
- wait for the next control iteration.

## C. Dropout exceeds grace

Then:

- send RC = 0;
- count a tracking pause;
- reset horizontal bias state;
- disable/reinitialize yaw hold state;
- reset position/velocity/yaw-rate filter history after reacquisition.

If the long pose timeout is exceeded, abort the flight.

This prevents derivative spikes after tracking reacquisition.

---

# 8. Historical filtering lessons from vertical dynamics

An early vertical diagnostic showed that the Tello does not behave like a simple instantaneous velocity actuator.

Representative historical observation:

```text
RC UD = 0 for ~4 s:
    natural height change ~ -0.041 m

UD = +15 for 1 s:
    height increased ~ +0.089 m

motion could continue after command removal
```

This supported the move away from naive high-gain P control toward velocity damping.

The derivative term is therefore not cosmetic. It compensates for measured momentum / lag / onboard-controller interaction.

---

# 9. Historical Y-filter tuning context

During 2.7.1 development, a Y controller with good position performance still showed oscillatory behavior.

The known design note was roughly:

```text
2.7.1.2:
    good Y position
    ~2.11 s oscillation
    RMS vY in last 5 s ~34 mm/s

2.7.1.3:
    KdY increased from ~0.30 to ~0.36
    Y velocity filter remained tau = 0.10 s
```

The goal was more velocity damping without changing every part of the controller at once.

This historical reasoning matters if future tuning revisits Kd or filter tau.

---

# 10. Signal filtering versus control saturation/slew

Do not mistake actuator limits for filters.

The controller also includes:

- world-speed clamps;
- RC clamps;
- RC slew-rate limits;
- minimum effective yaw RC;
- vertical asymmetric actuator scaling.

These shape command dynamics but serve different purposes from measurement filtering.

A clean analysis should distinguish:

```text
measurement noise / state estimation
controller law
command saturation
command slew limiting
actuator nonlinearity
safety override
```

Changing several at once makes flight evidence difficult to interpret.

---

# 11. Image-quality filtering: historical context

A historical manual/open-loop dataset had approximately:

```text
captured images:          62
quality-filter accepted:  52 / 62
quality threshold:        50
COLMAP registered:        only 2 / 62
```

This is one of the most important reconstruction lessons in the project.

It proves:

> **Passing an image blur/quality heuristic does not mean the image set is geometrically reconstructable.**

Possible reasons for poor registration included:

- weak or sparse texture;
- repeated texture;
- ambiguous/repetitive geometry;
- changing background;
- motion blur;
- exposure or lighting variation;
- insufficient image overlap;
- viewpoint inconsistency;
- too few useful feature correspondences.

Do **not** react to poor COLMAP registration by simply lowering a quality threshold.

---

# 12. What to inspect if COLMAP fails despite “good” image scores

A proper diagnostic separates image-level quality from matching geometry.

Potential checks include:

```text
actual saved resolution
focus / blur distribution
exposure consistency
object framing
background consistency
feature count per image
pairwise match count
geometric verification / inlier count
connected component of registered cameras
registration order
registered fraction
camera trajectory plausibility
image overlap around the whole orbit
```

The next controlled 150-image dataset provides a much better basis for this analysis than the old 62-image manual capture.

---

# 13. Current data-quality uncertainty: image resolution

The capture code's memory estimate assumes roughly:

```text
960 x 720 x 3
```

However recent stream initialization printed a frame shape around:

```text
(300, 400, 3)
```

This discrepancy is unresolved in the current handoff state.

Before treating resolution as a reconstruction limitation, inspect the **saved JPEG dimensions directly**.

Possible explanations include:

- the active frame object really is low resolution;
- a preview/downscaled frame is being exposed by the reader;
- saved images differ from the first reported stream frame;
- the memory estimate is simply stale documentation.

Do not infer which explanation is correct without checking the actual image files.

---

# 14. Current quality hierarchy

When judging a run, think in layers:

```text
Layer 1: tracking quality
    pose valid, low gaps, no jumps

Layer 2: state-estimate quality
    sensible filtered velocity/yaw rate

Layer 3: control quality
    bounded path/Y/yaw errors, no safety events

Layer 4: capture quality
    correct image count, spatial spacing, sharp frames, useful framing

Layer 5: reconstruction quality
    features/matches/registerable cameras/coherent geometry
```

A run can pass one layer and fail another.

Example:

- a 150/150 image capture can still reconstruct poorly;
- a controller can have a modest yaw error but still produce a perfectly usable dataset;
- a visually sharp image can still have too little texture for matching.

---

# 15. How an AI should use this context

After reading this file, do not immediately recommend a Kalman filter, Savitzky-Golay filter, Butterworth filter, optical-flow fusion or learned image-quality model.

Those may become relevant later, but the current project already has deliberate filtering choices backed by flight evidence.

If the user later asks for filter improvement:

1. identify which filter they mean;
2. inspect the relevant log/data first;
3. determine the observed failure mode;
4. change one major filtering/control assumption at a time;
5. compare before/after metrics.

If the user only wants context loaded, simply retain this information and wait.

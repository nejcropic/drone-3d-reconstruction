# AI Handoff — Image Capture, Dataset Structure and Pose Metadata

> **Mode:** context ingestion only  
> Current known capture baseline is built into `regulator_2_9_1_capture_150_images_y_down_200.py`.  
> Do not redesign the capture pipeline merely after reading this document.

---

# 1. Role of the capture subsystem

The capture subsystem is intentionally subordinate to flight safety.

Its job is to collect spatially distributed images around the object while associating them with the measured flight state.

The design principle is:

> **A camera/capture failure must not compromise flight control or safety.**

The controller should still be able to land safely if:

- the video stream fails;
- a frame is `None`;
- an image copy fails;
- capture is disabled;
- JPEG writing later fails.

---

# 2. Current target

Current `2.9.x` capture parameters:

```text
target images:          150
minimum desired:        120
angular spacing:        360 / 150 = 2.4°
JPEG quality:           95
```

Current base directory in the lab code:

```text
C:\Users\lakfe\Desktop\JT_DJTELLO\Slike
```

Each flight creates a unique directory similar to:

```text
capture_YYYYMMDD_HHMMSS
```

Existing captures are not intentionally overwritten.

---

# 3. Capture scheduler uses actual orbit progress

This is a critical design choice.

Capture is scheduled by **actual measured OptiTrack angular progress around the circle**, not elapsed time and not nominal commanded angular speed.

Nominal slots are approximately:

```text
0.0°
2.4°
4.8°
...
357.6°
```

The controller tracks actual polar angle around the circle center and accumulates signed progress.

Whenever one or more scheduled thresholds are crossed, the capture scheduler determines which slots are due.

If multiple capture thresholds are crossed within one 20 Hz control iteration:

- only one physical frame is copied;
- it is assigned to the latest crossed slot;
- earlier crossed slots are recorded as missed;
- the same frame is never duplicated under multiple nominal viewpoints.

This makes dataset accounting explicit and avoids fake image diversity.

---

# 4. Why actual-angle scheduling is important

The physical orbit has been much faster than the nominal parameter suggests.

The code may command:

```text
8 deg/s
```

while the actual measured 360° orbit has completed in roughly:

```text
19-20 s
```

If capture had been scheduled purely by time, that discrepancy would distort spatial viewpoint spacing.

Because scheduling uses actual angle, the spatial capture coverage can still be close to uniform.

This is one reason the capture system should not be rewritten around a timer without a strong reason.

---

# 5. No disk I/O during active orbit

The current capture system copies frames into RAM during flight.

Workflow:

```text
Tello video frame
      ↓
frame.copy()
      ↓
RAM buffer
      + associated metadata
      ↓
continue flying
      ↓
land
      ↓
write JPEG files to disk
      ↓
write metadata CSV + session JSON
```

The goal is to avoid potentially blocking disk writes inside the control loop.

The rough historical RAM estimate assumes:

```text
150 * 960 * 720 * 3 bytes ≈ 297 MiB
```

But actual recent stream shape printed around `300 x 400 x 3`, so the estimate may not match the current frame source.

---

# 6. Current frame-resolution uncertainty

A recent successful session printed:

```text
Video stream: active | initial frame shape=(300, 400, 3)
```

while the code comments/memory estimate assume:

```text
960 x 720 x 3
```

This is unresolved.

The next AI should not automatically “fix” the stream or change resize settings.

The correct first evidence, if the user asks about this issue, is:

```text
open several saved JPEGs
inspect exact width/height
inspect whether they are native or resized
compare visual sharpness
```

The saved image dimensions are more important than the memory-estimate constant.

---

# 7. Frame naming

Current image filenames look approximately like:

```text
img_0001_angle_000.0.jpg
img_0002_angle_002.5.jpg
...
```

The angle in the name reflects measured actual orbit progress at capture time, rounded for readability.

The authoritative values remain in metadata.

---

# 8. Per-image metadata

The capture code stores metadata similar to:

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

This makes the dataset useful not only for reconstruction but also for later auditing of:

- spatial spacing;
- pose quality;
- yaw alignment;
- controller commands;
- failed/missed viewpoints;
- image-resolution consistency.

---

# 9. Session outputs

A completed capture directory contains roughly:

```text
capture_YYYYMMDD_HHMMSS/
├── img_0001_....jpg
├── img_0002_....jpg
├── ...
├── capture_metadata.csv
└── capture_session.json
```

`capture_session.json` contains summary information such as:

- capture folder;
- target image count;
- minimum desired count;
- spacing;
- requested points;
- buffered frames;
- missed points;
- JPEG success/failure counts;
- orbit completion/progress;
- flight result;
- abort reason if any;
- starting battery.

Capture data is written even after a safety abort whenever possible, so an incomplete flight can still provide useful evidence.

---

# 10. Latest successful capture

A verified `2.9.1` run produced:

```text
Circle completed:          True
Progress:                  360.3°
Requested capture points:  150/150
Frames buffered:           150
JPEG written:              150
Missed:                    0
JPEG write failures:       0
Result:                    TARGET ACHIEVED
```

This is currently the best known controlled capture baseline.

The exact session path in that run was similar to:

```text
C:\Users\lakfe\Desktop\JT_DJTELLO\Slike\capture_20260826_172530
```

Treat the user's actual current filesystem as authoritative if they provide a newer dataset.

---

# 11. Other relevant capture runs

Another completed run produced approximately:

```text
149 JPEG
1 missed capture point
full 360° completed
```

A previous `2.9.0` run safety-aborted around:

```text
~288°
```

but still saved:

```text
121 images
0 JPEG write failures
```

This demonstrated that the capture buffer and post-flight persistence survived an aborted flight.

---

# 12. Capture is not the same as reconstruction success

A successful capture means:

- the expected viewpoints were reached spatially;
- images were actually obtained;
- metadata was saved.

It does **not** mean:

- the images are sharp enough;
- the object has enough texture;
- exposure is good;
- COLMAP will register them;
- Gaussian Splatting will reconstruct the object well.

Keep these layers separate.

---

# 13. Historical manual capture context

Before the closed-loop orbit was available, an open-loop/manual capture produced roughly:

```text
62 captured images
52 passed a quality filter
only 2 registered in COLMAP
```

The modern 150-image capture is a much stronger dataset candidate because it provides:

- controlled orbit geometry;
- consistent approximate radius;
- center-facing yaw;
- dense angular spacing;
- external pose metadata;
- fewer viewpoint gaps.

However its actual COLMAP performance still needs to be measured rather than assumed.

---

# 14. Camera pose versus rigid-body pose

Each capture currently records the **OptiTrack rigid-body pose**, not a fully calibrated camera optical-center pose.

For direct use of OptiTrack-derived camera poses, a rigid-body-to-camera transform is required:

```text
T_world_camera
    =
T_world_rigidbody
    *
T_rigidbody_camera
```

The full transform requires both:

```text
rotation
translation
```

A historical yaw offset alone is not enough.

Until extrinsics are calibrated, the metadata is excellent for diagnostics and trajectory auditing but should not automatically be treated as exact Nerfstudio camera extrinsics.

---

# 15. Timestamp synchronization context

Current metadata records capture-time wall clock and flight/control timing along with the most recent measured rigid-body pose.

This is useful but the handoff does not claim laboratory-grade camera exposure timestamp synchronization.

If the project later needs direct pose injection into reconstruction, the AI should distinguish:

```text
frame retrieval time
actual camera exposure time
OptiTrack sample time
Python control-loop time
```

That synchronization issue is more important for direct pose use than for standard COLMAP-based reconstruction.

---

# 16. What the next AI should retain

After reading this file, remember:

- 150-view actual-angle capture already works;
- the best run captured 150/150 with no misses;
- disk writes are intentionally deferred until after landing;
- capture metadata is already rich;
- capture errors are intentionally isolated from flight safety;
- actual JPEG resolution must still be verified;
- the next major proof is reconstruction quality, not merely whether files exist.

Do not start rewriting the capture manager unless the user asks for that specifically.

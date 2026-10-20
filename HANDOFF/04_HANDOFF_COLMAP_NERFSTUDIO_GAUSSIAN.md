# AI Handoff — COLMAP, Nerfstudio and Gaussian Splatting

> **Mode:** context ingestion only  
> **Last updated:** 2026-09-02  
> This file describes the reconstruction side of the project and the evidence already gathered.  
> Do not start reprocessing datasets or changing the flight controller simply because you have loaded this context.

---

# 1. Reconstruction goal

The reconstruction side should turn Tello images of an object into a useful 3D representation.

Preferred near-term pipeline:

```text
controlled Tello image capture
        ↓
inspect image quality / overlap
        ↓
COLMAP feature extraction + matching + camera registration
        ↓
Nerfstudio processed dataset
        ↓
Splatfacto / Gaussian Splatting
        ↓
visual and geometric evaluation
```

OptiTrack is currently most valuable for producing a controlled capture trajectory.

Using OptiTrack as the direct source of camera poses is a more advanced second path and requires extrinsic calibration.

---

# 2. Known working reconstruction environments

## 2.1 Historical laptop environment

A known working laptop environment was approximately:

```text
GPU:              RTX 3050 Laptop, 4 GB VRAM
Python:           3.10.20
PyTorch:          2.1.2+cu118
CUDA toolkit:     11.8
nvcc:             11.8.89
Nerfstudio:       1.1.5
gsplat:           1.4.0
COLMAP:           4.1.1 CUDA
GPU capability:   8.6
NumPy:            1.26.4
```

`gsplat` CUDA compilation was made to work using settings equivalent to:

```text
TORCH_CUDA_ARCH_LIST=8.6
MAX_JOBS=2
```

`ns-train splatfacto` was historically verified to launch/work.

Therefore, if the current environment still exists and works, do **not** spend time rebuilding it from scratch without evidence of a broken installation.

## 2.2 Verified laboratory environment — 2026-09-02

The complete COLMAP -> Nerfstudio -> Splatfacto pipeline is now verified on:

```text
User/root:               C:\Users\lakfe / C:\Users\lakfe\Desktop\JT_DJTELLO
GPU:                     NVIDIA GeForce RTX 4080, 16 GB
NVIDIA driver:           591.86
nvidia-smi CUDA API:     13.1
Python:                  3.10.21
Conda environment:       nerfstudio
PyTorch:                 2.1.2+cu118
PyTorch CUDA:            11.8
Conda CUDA toolkit:      11.8 / nvcc 11.8.89
System CUDA toolkit:     12.4
Nerfstudio:              1.1.5
gsplat:                  1.4.0
nerfacc:                 0.5.2
tiny-cuda-nn:            2.0, commit 749dd70c...
NumPy:                   1.26.4
COLMAP:                  4.1.1 CUDA, commit a0d785f
CMake:                   4.4.3
Ninja:                   1.13.2
Visual Studio / MSVC:    VS 2022 Community 17.8.3 / MSVC 19.38
GPU capability:          8.9
```

The newer CUDA number shown by `nvidia-smi` is the driver capability, not the
toolkit used to build PyTorch extensions. The working pinned build uses CUDA
11.8 consistently.

The environment passed:

```text
python -m pip check -> No broken requirements found
tinycudann import   -> OK
gsplat import       -> OK
nerfstudio import   -> OK
ns-process-data     -> OK
ns-train            -> OK
COLMAP CUDA build   -> OK
```

The RTX 4080 laboratory computer should now be treated as the primary verified
reconstruction system. Do not rebuild this environment unless there is evidence
that it is broken.

---

# 3. Historical COLMAP failure that matters

An early manual/open-loop dataset produced approximately:

```text
captured images:          62
quality-filter accepted:  52 / 62
COLMAP registered:        only 2 / 62
```

This is an important negative result.

The conclusion was **not** that the image-quality threshold was too strict.

The important lesson was:

> A dataset can contain many visually acceptable images and still fail camera registration because feature geometry and overlap are poor.

Possible historical causes included:

- sparse object texture;
- repeated/ambiguous features;
- repetitive geometry;
- inconsistent background;
- lighting changes;
- motion blur;
- weak overlap;
- inconsistent viewpoints.

Do not merely lower the blur/quality threshold if a modern dataset registers poorly.

---

# 4. Why the new 150-image dataset is different

The modern capture branch now provides:

- a closed-loop circular orbit;
- approximately fixed 0.50 m radius;
- actual-angle viewpoint spacing;
- 150 target images, about every 2.4°;
- center-facing yaw;
- external rigid-body pose metadata;
- no time-phase chasing;
- a latest verified 150/150 full-orbit capture.

This is a much stronger COLMAP input than the old manual dataset. The missing
experimental proof was obtained on **2026-09-02**:

```text
dataset:                  capture_20260826_172530
input images:             150
COLMAP registered:        150 / 150
matching:                 exhaustive
Nerfstudio preprocessing: successful
Splatfacto:               30,000 / 30,000 iterations
Viewer:                   working
user visual assessment:   good Gaussian Splatting result
```

The controlled capture has therefore moved from “promising” to a verified
end-to-end baseline.

---

# 5. Resolved key question and new evaluation question

The earlier key question was:

> **How many images from the newest controlled 150-image orbit does COLMAP register, and why?**

Answer: **150/150 images registered**, versus only 2/62 in the historical
manual/open-loop dataset. Splatfacto then completed a full 30,000-step training
and produced a good working visual result.

The next question is now:

> **How good and repeatable is the reconstruction, and which remaining defects are caused by capture, scene appearance or model settings?**

Useful outputs to record include:

```text
input image count
feature count distribution
candidate matched pairs
geometrically verified pairs
registered image count
registered fraction
largest connected camera component
camera trajectory shape
failed/unregistered image locations around the orbit
reprojection errors
```

Preserve the same outputs for future comparisons. The old `2/62` result remains
valuable as a negative baseline, but it is no longer the current project state.

---

# 6. Image inspection before blaming COLMAP

Before deep parameter tuning, inspect the modern JPEG dataset for:

- exact image dimensions;
- focus/sharpness;
- motion blur;
- exposure;
- object filling enough of the frame;
- whether the whole object remains visible;
- whether background features are consistent;
- repeated/identical frames;
- missing angular sectors;
- compression artifacts;
- lighting changes around the 360° orbit.

A known unresolved issue is that the Tello stream initialization reported frame shape around:

```text
300 x 400 x 3
```

while older assumptions expected approximately:

```text
960 x 720
```

The saved JPEG files should be inspected directly before deciding whether resolution is a bottleneck.

---

# 7. Recommended reconstruction path A: COLMAP estimates camera poses

This is the safer current approach.

Conceptually:

```text
150-image capture
    ↓
image inspection
    ↓
COLMAP / Nerfstudio preprocessing
    ↓
COLMAP camera poses
    ↓
Nerfstudio dataset
    ↓
Splatfacto / Gaussian Splatting
```

This route does not require the OptiTrack rigid-body-to-camera extrinsic transform to be solved first.

It should be used as the baseline because:

- it tests whether the image data itself is geometrically sufficient;
- it avoids injecting potentially wrong external camera poses;
- it provides an independent camera trajectory that can later be compared with OptiTrack.

Verified commands for the successful laboratory run were:

```bat
conda activate nerfstudio
ns-process-data images --data "C:\Users\lakfe\Desktop\JT_DJTELLO\Slike\capture_20260826_172530" --output-dir "C:\Users\lakfe\Desktop\JT_DJTELLO\nerfstudio_data\capture_20260826_172530" --matching-method exhaustive --camera-type perspective
cd /d "C:\Users\lakfe\Desktop\JT_DJTELLO"
ns-train splatfacto --data "C:\Users\lakfe\Desktop\JT_DJTELLO\nerfstudio_data\capture_20260826_172530"
```

Each flight is stored in its own `capture_<timestamp>` directory. Always pass
the directory of one specific capture, not the parent `Slike` directory that
contains multiple flights.

## 7.1 Installation decisions and fixes from 2026-09-02

The old `egauss` environment had inconsistent package metadata and was not
reused. A clean Python 3.10 Conda environment named `nerfstudio` was built.

`tiny-cuda-nn` initially failed before compilation because the temporary Pip
build environment did not contain `pkg_resources`. The working pinned command
was:

```bat
python -m pip install "setuptools==69.5.1" wheel
python -m pip install --no-build-isolation "git+https://github.com/NVlabs/tiny-cuda-nn.git@749dd70c5afc5a9dadb85e5652ed65d55e0ba187#subdirectory=bindings/torch"
```

Nerfstudio and FFmpeg were installed with:

```bat
python -m pip install "nerfstudio==1.1.5"
conda install -c conda-forge ffmpeg -y
```

FFmpeg is required by `ns-process-data` even for an image-directory input.

The RTX 4080 build environment used:

```bat
call "C:\Program Files\Microsoft Visual Studio\2022\Community\VC\Auxiliary\Build\vcvars64.bat"
set "CUDA_HOME=%CONDA_PREFIX%"
set "CUDA_PATH=%CONDA_PREFIX%"
set "TORCH_CUDA_ARCH_LIST=8.9"
set "TCNN_CUDA_ARCHITECTURES=89"
set "MAX_JOBS=2"
set "NVCC_PREPEND_FLAGS=-DWIN32_LEAN_AND_MEAN"
```

COLMAP is installed at:

```text
C:\Users\lakfe\Tools\colmap-x64-windows-cuda
```

A persistent environment-local wrapper exists at:

```text
C:\Users\lakfe\.conda\envs\nerfstudio\Scripts\colmap.bat
```

Its contents are:

```bat
@echo off
call "C:\Users\lakfe\Tools\colmap-x64-windows-cuda\COLMAP.bat" %*
```

## 7.2 Required COLMAP 4.1.1 compatibility patch

Nerfstudio 1.1.5 generated obsolete COLMAP options:

```text
--SiftExtraction.use_gpu
--SiftMatching.use_gpu
```

COLMAP 4.1.1 expects:

```text
--FeatureExtraction.use_gpu
--FeatureMatching.use_gpu
```

The two strings were replaced in:

```text
%CONDA_PREFIX%\Lib\site-packages\nerfstudio\process_data\colmap_utils.py
```

Without this patch, preprocessing stops before feature extraction with
`unrecognised option '--SiftExtraction.use_gpu'`. Reapply the change if a
Nerfstudio reinstall overwrites the installed file.

## 7.3 Saved successful model

```text
Config:
C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\capture_20260826_172530\splatfacto\2026-09-02_155116\config.yml

Checkpoint directory:
C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\capture_20260826_172530\splatfacto\2026-09-02_155116\nerfstudio_models
```

Reopen it with:

```bat
conda activate nerfstudio
ns-viewer --load-config "C:\Users\lakfe\Desktop\JT_DJTELLO\outputs\capture_20260826_172530\splatfacto\2026-09-02_155116\config.yml"
```

After training finished, pressing `Ctrl+C` produced a `KeyboardInterrupt` in
`Trainer._train_complete_viewer()` while it was sleeping in the Viewer loop.
This is normal manual Viewer shutdown; training and checkpoints were already
complete.

---

# 8. Reconstruction path B: direct or assisted OptiTrack poses

A more advanced path is:

```text
OptiTrack rigid-body pose
        +
rigid-body -> camera extrinsic calibration
        +
pose/image time synchronization
        ↓
world -> camera pose
        ↓
custom Nerfstudio transforms / pose priors / direct initialization
```

This could reduce dependence on COLMAP and provide better diagnostics.

But it should **not** be rushed.

Wrong external poses can be worse than letting COLMAP estimate poses.

---

# 9. Camera extrinsic calibration is not solved yet

OptiTrack tracks the rigid body, not the Tello camera optical center.

The desired relationship is:

```text
T_world_camera = T_world_rigidbody * T_rigidbody_camera
```

The unknown extrinsic includes:

```text
3D rotation
3D translation
```

A previously observed yaw offset around `-7.94°` is only a historical clue. It is not enough to define the transform.

Do not use that number as a full camera calibration.

Potential future calibration methods may involve:

- checkerboard / AprilTag / calibration target;
- synchronized known camera poses;
- hand-eye style calibration;
- optimization against COLMAP-derived poses.

Which method to use should depend on the user's actual hardware access and desired accuracy.

---

# 10. Tello camera calibration context

The handoff does not claim that the final camera intrinsics/distortion model is fully characterized.

If COLMAP/Nerfstudio registration is weak, consider whether the following are known:

```text
focal length / intrinsics
principal point
lens distortion
actual image resolution
whether images are digitally resized/cropped
```

But do not assume intrinsics are the primary problem before inspecting feature matching and image quality.

COLMAP can often estimate useful intrinsics if the image set is strong enough.

---

# 11. What poor registration should trigger diagnostically

If only a small fraction registers, avoid random parameter changes.

A useful diagnostic progression is:

```text
1. verify exact image set and dimensions
2. inspect blur/exposure/framing
3. inspect feature counts
4. inspect pairwise matching density
5. inspect geometric verification / inliers
6. inspect camera graph connectivity
7. inspect which angular sectors fail
8. compare failed sectors with flight metadata
9. only then change capture or COLMAP settings
```

The pose metadata allows useful cross-analysis:

- do failures correlate with high yaw error?
- do failures correlate with vertical recovery?
- do failures occur at maximum physical speed?
- do failures cluster in poor-light directions?
- do failures align with low-texture object faces?

This is a major advantage of the modern pipeline.

---

# 12. Gaussian Splatting success criteria

Do not call the project successful merely because training starts or finishes.

The 2026-09-02 baseline goes further than launch-only success: COLMAP registered
all 150 images, the full Splatfacto training completed, the Viewer worked, and
the user reported that the Gaussian reconstruction looked good. This is a
verified useful baseline, although it is not yet a formal quantitative quality
study.

A useful reconstruction should be evaluated for:

- whether the object shape is coherent;
- whether all major viewpoints are represented;
- floaters/artifacts;
- background contamination;
- holes/missing regions;
- camera trajectory plausibility;
- novel-view visual quality;
- stability across repeated training runs or datasets.

A strong project result should connect reconstruction defects to measurable capture conditions.

---

# 13. Relationship between controller tuning and reconstruction quality

One of the most important context points is that the flight controller may already be good enough for reconstruction.

Current best XZ radial RMS is around:

```text
15 mm
```

with dense 150-view spatial coverage.

Therefore do not keep optimizing XZ path error indefinitely unless reconstruction evidence shows a benefit.

Possible reconstruction bottlenecks may instead be:

- motion blur due to fast physical orbit;
- yaw lag causing poor object framing;
- low image resolution;
- weak texture;
- lighting;
- camera distortion;
- background inconsistency.

The reconstruction results should now help decide whether further flight tuning is worth the effort.

---

# 14. Actual orbit speed and reconstruction

Although the nominal angular-speed setting is 8°/s, actual measured flights have completed 360° in roughly 19–20 s.

This can affect:

- blur;
- rolling-shutter effects;
- yaw lag;
- per-view sharpness.

Because actual-angle scheduling keeps viewpoint spacing good, the speed mismatch is primarily an image-quality/dynamics issue, not a spacing issue.

If images are sharp and COLMAP registers well, do not slow the drone simply because nominal/actual speeds differ.

If failures correlate with blur or yaw lag, then deliberately reducing physical speed becomes justified.

---

# 15. Useful comparison strategy for future datasets

Treat datasets as experiments.

For each important capture, preserve:

```text
controller version
flight CSV/JSON
capture_session.json
capture_metadata.csv
image directory
COLMAP registration statistics
Nerfstudio processing result
Gaussian Splatting result
notes about lighting/object/background
```

This makes it possible to answer questions such as:

- Did controller version improve registration?
- Did slower orbit improve feature matching?
- Did better texture/background help more than lower path error?
- Did yaw tuning matter?

Without this pairing, reconstruction work can become guesswork.

---

# 16. Current likely reconstruction priorities

These are contextual priorities, not an automatic action list:

```text
1. preserve the 150/150 source images, processed dataset, config and checkpoints
2. save representative Viewer screenshots or a rendered camera path
3. document floaters, holes, background contamination and weak viewpoints
4. verify and record actual saved JPEG dimensions
5. compare future datasets against the exact 2026-09-02 baseline
6. change flight/control only when a reconstruction or safety defect justifies it
7. calibrate rigid-body-to-camera extrinsics later if direct pose use is desired
```

---

# 17. AI behavior after reading this file

Do not immediately:

- rebuild Nerfstudio;
- reinstall CUDA;
- reprocess or retrain `capture_20260826_172530` without a comparison purpose;
- force external OptiTrack poses into Nerfstudio;
- lower COLMAP thresholds blindly;
- redesign the controller;
- generalize one successful 150-image result to every future capture.

Instead, retain the verified project state. The current source dataset,
processed dataset, Splatfacto config and checkpoints are a known-good baseline.
Wait for the user to request evaluation, export, comparison with another
capture, or a deliberate pipeline change.

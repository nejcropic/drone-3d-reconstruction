"""Render a synthetic physical-format session of a known object. Not camera or flight data.

The folder has the same files as a recorded flight, so the complete reconstruction chain can
be checked against exact geometry, camera calibration and video delay.
Needs: uv run --with mujoco==3.3.7 (headless Linux: MUJOCO_GL=egl).
"""

import argparse
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np

from drone_capture.capture.calibration import quaternion_xyzw, rotation_matrix
from drone_capture.trajectory import CaptureWaypoint, TimedTrajectory

SIZE = (960, 720)
FOCAL = 920.0  # Tello SDK video; SfM on two recorded flights gave 916-926 px
DELAY = 0.10
# Body nose is -Z, right +X, up +Y. The camera looks 12 deg below the nose.
TILT = math.radians(12)
BODY_FROM_CAMERA = np.array([[1, 0, 0], [0, -math.cos(TILT), -math.sin(TILT)], [0, math.sin(TILT), -math.cos(TILT)]])
OFFSET = np.array([0.004, -0.018, -0.052])
CENTER = np.array([-0.61, 1.10, -1.96])  # Motive metres: base centre of the object
Z_UP = np.array([[1.0, 0, 0], [0, 0, -1], [0, 1, 0]])
# Union of boxes in MuJoCo axes relative to the base centre: (centre, full size). Not convex.
PARTS = (((0.0, 0.0, 0.04), (0.20, 0.14, 0.08)), ((-0.05, 0.01, 0.125), (0.08, 0.10, 0.09)))
EXTENT = np.array([0.20, 0.14, 0.17])


def texture(seed, size=512):
    """Multi-scale colour noise: features at every viewing distance, different on every face."""
    rng = np.random.default_rng(seed)
    image = np.zeros((size, size, 3))
    for cells, weight in ((8, 0.35), (32, 0.35), (128, 0.3)):
        image += weight * cv2.resize(rng.random((cells, cells, 3)), (size, size), interpolation=cv2.INTER_CUBIC)
    return np.clip(255 * (image - 0.2) / 0.6, 0, 255).astype(np.uint8)


def scene():
    import mujoco

    spec = mujoco.MjSpec()
    spec.visual.global_.offwidth, spec.visual.global_.offheight = SIZE
    spec.visual.quality.offsamples = 4
    spec.visual.headlight.ambient[:] = 0.75
    spec.visual.headlight.diffuse[:] = 0.2
    spec.visual.headlight.specular[:] = 0
    spec.visual.map.znear = 0.01
    base = Z_UP @ CENTER
    faces = 0
    for k, ((x, y, z), full) in enumerate(PARTS):
        half = np.array(full) / 2
        # Each face is its own thin textured plate: exact outer dimensions and distinct textures.
        for axis in range(3):
            for sign in (-1, 1):
                faces += 1
                name = f"t{faces}"
                pixels = texture(faces)
                tex = spec.add_texture(name=name, type=mujoco.mjtTexture.mjTEXTURE_2D, width=512, height=512, nchannel=3)
                tex.data = pixels.tobytes()
                material = spec.add_material(name=name, specular=0, reflectance=0)
                material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = name
                material.texuniform, material.texrepeat = False, [1, 1]
                normal = np.zeros(3)
                normal[axis] = sign
                u = np.roll(np.abs(normal), 1)
                frame = np.column_stack([u, np.cross(normal, u), normal])
                geom = spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, material=name,
                                               size=[float(np.abs(u) @ half), float(np.abs(np.cross(normal, u)) @ half), 1],
                                               pos=base + [x, y, z] + normal * half)
                quat = np.zeros(4)
                mujoco.mju_mat2Quat(quat, frame.ravel())
                geom.quat = quat
    tex = spec.add_texture(name="floor", type=mujoco.mjtTexture.mjTEXTURE_2D, width=2048, height=2048, nchannel=3)
    tex.data = (texture(99, 2048) // 2 + 40).astype(np.uint8).tobytes()
    material = spec.add_material(name="floor", specular=0, reflectance=0)
    material.textures[mujoco.mjtTextureRole.mjTEXROLE_RGB] = "floor"
    spec.worldbody.add_geom(type=mujoco.mjtGeom.mjGEOM_PLANE, size=[0.6, 0.6, 1], pos=base, material="floor")
    camera = spec.worldbody.add_camera(name="tello", mode=mujoco.mjtCamLight.mjCAMLIGHT_FIXED)
    camera.fovy = math.degrees(2 * math.atan(SIZE[1] / 2 / FOCAL))
    return spec.compile()


def body_path(heights, radius, speed):
    """Stacked circles with body yaw towards the object, plus small tracking errors and tilt."""
    points = []
    for height in heights:
        for k in range(121):
            a = math.tau * k / 120
            points.append(CaptureWaypoint(CENTER[0] + radius * math.cos(a), CENTER[1] + height,
                                          CENTER[2] + radius * math.sin(a), -math.cos(a), -math.sin(a), False))
    path = TimedTrajectory(points, speed_m_s=speed, yaw_rate_deg_s=60)

    def at(t):
        reference = path.at(min(max(t, 0.0), path.duration))
        position = np.array(reference.position) + 0.012 * np.sin([0.9 * t, 0.7 * t + 1, 1.1 * t + 2])
        # Yaw 0 points along +X while the tracked nose is -Z.
        yaw = math.radians(reference.yaw_deg - 90 + 1.5 * math.sin(0.8 * t))
        tilt = cv2.Rodrigues(np.radians([2.0 * math.sin(1.3 * t), 0, 2.0 * math.sin(1.1 * t + 1)]))[0]
        turn = np.array([[math.cos(yaw), 0, math.sin(yaw)], [0, 1, 0], [-math.sin(yaw), 0, math.cos(yaw)]])
        return position, turn @ tilt

    return at, path.duration


def render(output, *, frames=72, heights=(0.16, 0.30), radius=0.60, speed=0.15, blurred=0.1, seed=0,
           scenario="clean"):
    import mujoco

    output = Path(output)
    (output / "frames").mkdir(parents=True, exist_ok=False)
    model = scene()
    data = mujoco.MjData(model)
    mujoco.mj_forward(model, data)
    renderer = mujoco.Renderer(model, SIZE[1], SIZE[0])
    rng = np.random.default_rng(seed)
    at, duration = body_path(heights, radius, speed)

    def view(t):
        position, body = at(t)
        world_camera = Z_UP @ body @ BODY_FROM_CAMERA
        data.cam_xpos[0] = Z_UP @ (position + body @ OFFSET)
        # MuJoCo cameras look along -z with y up; OpenCV along +z with y down.
        data.cam_xmat[0] = (world_camera @ np.diag([1.0, -1, -1])).ravel()
        renderer.update_scene(data, camera=0)
        return renderer.render().astype(np.float32)

    try:
        with (output / "frames.csv").open("w", newline="", encoding="utf-8") as f:
            writer = csv.writer(f)
            writer.writerow(("sequence", "filename", "observed_monotonic_seconds"))
            for k in range(frames):
                t = duration * (k + 0.5) / frames
                if rng.random() < blurred:
                    image = np.mean([view(t + dt) for dt in np.linspace(-0.12, 0.12, 9)], axis=0)
                else:
                    image = view(t)
                image = np.clip(image * rng.normal(1, 0.03) + rng.normal(0, 2.0, image.shape), 0, 255).astype(np.uint8)
                name = f"{k + 1:08d}.jpg"
                cv2.imwrite(str(output / "frames" / name), image[:, :, ::-1], [cv2.IMWRITE_JPEG_QUALITY, 95])
                writer.writerow((k + 1, name, 1000 + t + DELAY))
    finally:
        renderer.close()
    with (output / "poses.csv").open("w", newline="", encoding="utf-8") as p:
        writer = csv.writer(p)
        writer.writerow(("rigid_body_id", "frame_number", "session_generation", "x_m", "y_m", "z_m", "qx", "qy", "qz",
                         "qw", "tracking_valid", "reported_tracking_valid", "invalid_reason", "sample_state",
                         "age_seconds", "source_timestamp_seconds", "received_monotonic_seconds"))
        for i in range(int((duration + 1) * 120)):
            t = i / 120 - 0.5
            position, body = at(t)
            position = position + rng.normal(0, 0.0003, 3)
            writer.writerow((15, i, 0, *position, *quaternion_xyzw(body), 1, 1, "", "valid", 0, 500 + t, 1000 + t))
    result = {"synthetic": True, "mode": "render", "scenario": scenario, "landing_confirmed": False,
              "reference_completed": True, "termination": "render", "control_start": 1000.0,
              "control_end": 1000.0 + duration + DELAY, "body": 15,
              "settings": {"center_xz_m": [CENTER[0], CENTER[2]], "radius_m": radius, "object_radius_m": 0.15}}
    (output / "result.json").write_text(json.dumps(result, indent=2) + "\n", encoding="utf-8")
    base = Z_UP @ CENTER
    truth = {
        "synthetic": True, "size_m": EXTENT.tolist(),
        "bounds_mujoco_m": [*(base - [0.13, 0.10, -0.004]), *(base + [0.13, 0.10, 0.20])],
        "parts_mujoco_m": [{"center": (base + c).tolist(), "size": list(s)} for c, s in PARTS],
    }
    (output / "truth.json").write_text(json.dumps(truth, indent=2) + "\n", encoding="utf-8")
    calibration = {
        "synthetic": True, "schema_version": 1, "camera_model": "OPENCV", "rigid_body_id": 15, "pose_clock": "source",
        "intrinsics": {"width": SIZE[0], "height": SIZE[1], "fx": FOCAL, "fy": FOCAL, "cx": SIZE[0] / 2,
                       "cy": SIZE[1] / 2, "k1": 0.0, "k2": 0.0, "p1": 0.0, "p2": 0.0},
        "relative_delay_seconds": DELAY, "translation_body_m": OFFSET.tolist(),
        "quaternion_body_from_camera_xyzw": quaternion_xyzw(BODY_FROM_CAMERA).tolist(),
    }
    (output / "calibration.json").write_text(json.dumps(calibration, indent=2) + "\n", encoding="utf-8")
    assert np.allclose(rotation_matrix(calibration["quaternion_body_from_camera_xyzw"]), BODY_FROM_CAMERA)
    return truth


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    parser.add_argument("output", type=Path)
    parser.add_argument("--frames", type=int, default=72)
    parser.add_argument("--heights", type=float, nargs="+", default=[0.16, 0.30], help="Above the object base (m).")
    parser.add_argument("--radius", type=float, default=0.60)
    parser.add_argument("--speed", type=float, default=0.15)
    parser.add_argument("--blurred", type=float, default=0.1, help="Fraction of motion-blurred frames.")
    parser.add_argument("--seed", type=int, default=0)
    args = parser.parse_args(argv)
    print(json.dumps(render(**vars(args)), indent=2))


if __name__ == "__main__":
    main()

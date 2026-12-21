"""Camera calibration against a rendered board with known intrinsics, extrinsics and delay."""

import csv
import json
import math

import cv2
import numpy as np
import pytest

from drone_capture.capture import calibration as cal
from drone_capture.capture.video_sync import PoseTimeline, SpatialPose, camera_pose
from drone_capture.models import OptiTrackMeasurement
from scripts.reconstruction import calibrate_camera

SIZE = (960, 720)
TRUE = dict(width=960, height=720, fx=921.0, fy=918.0, cx=470.0, cy=366.0, k1=-0.02, k2=0.03, p1=0.001, p2=-0.0005)
DELAY = 0.17
OFFSET = np.array([0.012, -0.031, -0.044])  # body frame, metres
SQUARE = 0.045


def rotation(axis, degrees):
    return cv2.Rodrigues(np.asarray(axis, dtype=float) / np.linalg.norm(axis) * math.radians(degrees))[0]


# Body nose is -Z, right +X, up +Y: camera x right, y down, z forward, tilted 11 deg down.
BODY_FROM_CAMERA = np.diag([1.0, -1, -1]) @ rotation([1, 0, 0], -11)
WORLD_FROM_BOARD_R = np.array([[1.0, 0, 0], [0, -1, 0], [0, 0, -1]])  # board faces +Z, its y axis points down
WORLD_FROM_BOARD_T = np.array([-0.18, 1.2, -1.0])


def body_pose(t, tilt=1.0):
    """Handheld motion with yaw, pitch and roll; the camera keeps the board in view."""
    r = rotation([0, 1, 0], 14 * math.sin(1.1 * t)) @ rotation([1, 0, 0], tilt * 13 * math.sin(1.7 * t + 1) + 10) \
        @ rotation([0, 0, 1], tilt * 25 * math.sin(1.3 * t + 2))
    position = np.array([0.18 * math.sin(0.9 * t + 1), 1.05 + 0.1 * math.sin(1.3 * t), -0.35 + 0.12 * math.cos(0.7 * t)])
    return r, position


def pose_rows(duration, tilt=1.0):
    for i in range(int(duration * 120)):
        t = i / 120
        r, p = body_pose(t, tilt)
        yield i, t, p, cal.quaternion_xyzw(r)


def timeline(duration=20.0, tilt=1.0, shift=0.0):
    return PoseTimeline([OptiTrackMeasurement(15, i, *p, *q, True, True, t, t + shift, 0)
                         for i, t, p, q in pose_rows(duration, tilt)])


def true_camera(t, tilt=1.0):
    """board_from_camera at exposure time t."""
    r, p = body_pose(t, tilt)
    world_r, world_p = r @ BODY_FROM_CAMERA, p + r @ OFFSET
    return WORLD_FROM_BOARD_R.T @ world_r, WORLD_FROM_BOARD_R.T @ (world_p - WORLD_FROM_BOARD_T)


def test_quaternion_matrix_round_trip():
    rng = np.random.default_rng(1)
    for q in [*rng.normal(size=(50, 4)), np.array([1.0, 0, 0, 0]), np.array([0, 1.0, 0, 0]), np.array([0, 0, 1.0, 0])]:
        r = cal.rotation_matrix(q)
        np.testing.assert_allclose(r @ r.T, np.eye(3), atol=1e-12)
        np.testing.assert_allclose(cal.rotation_matrix(cal.quaternion_xyzw(r)), r, atol=1e-12)
    # The matrix must agree with the quaternion algebra already used by the pose pipeline.
    q, t = rng.normal(size=4), rng.normal(size=3)
    moved = camera_pose(SpatialPose((0.0, 0.0, 0.0), tuple(q)), translation_body_m=t,
                        quaternion_body_from_camera_xyzw=(0, 0, 0, 1))
    np.testing.assert_allclose(moved.position_m, cal.rotation_matrix(q) @ t, atol=1e-12)


def test_extrinsics_and_delay_recovered_with_noise():
    rng = np.random.default_rng(3)
    times = np.arange(0.5, 19, 0.25)
    poses = [true_camera(t) for t in times]
    r = np.array([p[0] @ rotation(rng.normal(size=3), rng.normal(0, 0.15)) for p in poses])
    c = np.array([p[1] + rng.normal(0, 0.001, 3) for p in poses])
    c[4] += 0.3  # one wrong detection must not bias the result
    result, quality = cal.calibrate_extrinsics(timeline(), times + DELAY, r, c)
    assert result["relative_delay_seconds"] == pytest.approx(DELAY, abs=0.003)
    np.testing.assert_allclose(result["translation_body_m"], OFFSET, atol=0.002)
    recovered = cal.rotation_matrix(result["quaternion_body_from_camera_xyzw"])
    assert cal._angles_deg((recovered.T @ BODY_FROM_CAMERA)[None])[0] < 0.15
    assert quality["target_scale"] == pytest.approx(1, abs=0.01) and 0.7 * len(times) < quality["used"] < len(times)
    # Applying it through the production transform must return the true camera centre.
    body_r, body_t = body_pose(3.0)
    out = camera_pose(SpatialPose(tuple(body_t), tuple(cal.quaternion_xyzw(body_r))),
                      translation_body_m=result["translation_body_m"],
                      quaternion_body_from_camera_xyzw=result["quaternion_body_from_camera_xyzw"])
    np.testing.assert_allclose(out.position_m, body_t + body_r @ OFFSET, atol=0.003)


def test_image_stabilization_does_not_bias_the_delay():
    # A stabilized crop follows a smoothed attitude: the image rotates less and later than the body.
    times = np.arange(0.5, 19, 0.25)
    poses = [(true_camera(t)[0] @ rotation([1, 0, 0], 2 * math.sin(1.7 * t)), true_camera(t)[1]) for t in times]
    r, c = (np.array(v) for v in zip(*poses))
    result, quality = cal.calibrate_extrinsics(timeline(), times + DELAY, r, c)
    assert result["relative_delay_seconds"] == pytest.approx(DELAY, abs=0.002)
    np.testing.assert_allclose(result["translation_body_m"], OFFSET, atol=1e-3)
    assert 1 < quality["rotation_rms_deg"] < 2


def test_unknown_target_scale_is_recovered_for_sfm():
    times = np.arange(0.5, 19, 0.25)
    poses = [true_camera(t) for t in times]
    r, c = np.array([p[0] for p in poses]), np.array([p[1] for p in poses]) * 7
    result, quality = cal.calibrate_extrinsics(timeline(), times + DELAY, r, c, known_scale=False)
    np.testing.assert_allclose(result["translation_body_m"], OFFSET, atol=1e-3)
    assert quality["target_scale"] == pytest.approx(1 / 7, rel=1e-3)
    with pytest.raises(ValueError, match="square size"):
        cal.calibrate_extrinsics(timeline(), times + DELAY, r, c)


def test_degenerate_motions_are_rejected():
    times = np.arange(0.5, 19, 0.25)

    def yaw_only(t):
        r = rotation([0, 1, 0], 20 * math.sin(1.1 * t))
        return r, np.array([0.2 * math.sin(t), 1.0, 0.0])

    samples = [OptiTrackMeasurement(15, i, *yaw_only(i / 120)[1], *cal.quaternion_xyzw(yaw_only(i / 120)[0]),
                                    True, True, i / 120, i / 120, 0) for i in range(2400)]
    cameras = [(yaw_only(t)[0] @ BODY_FROM_CAMERA, yaw_only(t)[1]) for t in times]
    r, c = (np.array(v) for v in zip(*cameras))
    with pytest.raises(ValueError, match="second axis"):
        cal.calibrate_extrinsics(PoseTimeline(samples), times, r, c)
    # No rotation at all: nothing constrains the delay.
    still = [OptiTrackMeasurement(15, i, 0.0, 1.0, 0.0, 0.0, 0.0, 0.0, 1.0, True, True, i / 120, i / 120, 0)
             for i in range(2400)]
    with pytest.raises(ValueError, match="Delay|second axis"):
        cal.calibrate_extrinsics(PoseTimeline(still), times, np.tile(np.eye(3), (len(times), 1, 1)),
                                 np.zeros((len(times), 3)))


def render(target_image, t):
    r, p = true_camera(t)
    camera, distortion = calibrate_camera.camera_matrix(TRUE)
    # Ideal pinhole warp of the planar board, then the lens distortion.
    scale = SQUARE * calibrate_camera.SQUARES[0] / target_image.shape[1]
    plane = np.column_stack([r.T[:, 0], r.T[:, 1], -r.T @ p])
    homography = camera @ plane @ np.diag([scale, scale, 1.0])
    ideal = cv2.warpPerspective(target_image, homography, SIZE, flags=cv2.INTER_AREA, borderValue=255)
    grid = np.stack(np.meshgrid(np.arange(SIZE[0]), np.arange(SIZE[1])), axis=-1).astype(np.float32)
    source = cv2.undistortPoints(grid.reshape(-1, 1, 2), camera, distortion, P=camera).reshape(SIZE[1], SIZE[0], 2)
    return cv2.remap(ideal, source, None, cv2.INTER_LINEAR, borderValue=255)


def write_session(folder, start):
    (folder / "frames").mkdir(parents=True)
    page = calibrate_camera.board(SQUARE).generateImage((8 * 150, 6 * 150), marginSize=0)
    with (folder / "frames.csv").open("w", newline="") as f, (folder / "poses.csv").open("w", newline="") as p:
        frames, poses = csv.writer(f), csv.writer(p)
        frames.writerow(("sequence", "filename", "observed_monotonic_seconds"))
        poses.writerow(("rigid_body_id", "frame_number", "session_generation", "x_m", "y_m", "z_m", "qx", "qy", "qz",
                        "qw", "tracking_valid", "reported_tracking_valid", "source_timestamp_seconds",
                        "received_monotonic_seconds"))
        for i, t, position, q in pose_rows(start + 14):
            if t >= start:
                # Windows receive clock: 15.6 ms steps, while the source clock stays smooth.
                poses.writerow((15, i, 0, *position, *q, 1, 1, t, math.floor((t + 100) / 0.015625 + 1) * 0.015625))
        for k in range(28):
            t = start + 0.5 + k * 0.45
            cv2.imwrite(str(folder / "frames" / f"{k:03}.jpg"), render(page, t), [cv2.IMWRITE_JPEG_QUALITY, 95])
            frames.writerow((k, f"{k:03}.jpg", t + 100 + 0.0078 + DELAY))
    return folder


def test_complete_calibration_from_rendered_recording(tmp_path):
    session = write_session(tmp_path / "a", 0.0)
    output = tmp_path / "calibration.json"
    result = calibrate_camera.calibrate(session, output, square_mm=1000 * SQUARE)
    values = result["intrinsics"]
    for key in ("fx", "fy"):
        assert values[key] == pytest.approx(TRUE[key], rel=0.01)
    for key in ("cx", "cy"):
        assert values[key] == pytest.approx(TRUE[key], abs=8)
    assert result["relative_delay_seconds"] == pytest.approx(DELAY, abs=0.006)
    np.testing.assert_allclose(result["translation_body_m"], OFFSET, atol=0.006)
    assert result["pose_clock"] == "source" and result["rigid_body_id"] == 15
    assert cal.load_calibration(output, require_extrinsics=True, body=15) == json.loads(output.read_text())
    with pytest.raises(ValueError, match="belongs to rigid body"):
        cal.load_calibration(output, body=1)
    with pytest.raises(ValueError, match="not used"):
        calibrate_camera.check(output, session)
    report = calibrate_camera.check(output, write_session(tmp_path / "b", 20.0))
    assert report["position_rms_m"] < 0.004 and report["rotation_rms_deg"] < 0.5
    with pytest.raises(FileExistsError):
        calibrate_camera.calibrate(session, output, square_mm=1000 * SQUARE)
    with pytest.raises(ValueError, match="square size"):
        calibrate_camera.calibrate(session, tmp_path / "wrong.json", square_mm=1100 * SQUARE)


def test_incomplete_calibration_is_not_silently_completed(tmp_path):
    path = tmp_path / "cal.json"
    path.write_text(json.dumps({"intrinsics": TRUE}))
    assert cal.load_calibration(path)["intrinsics"]["fx"] == TRUE["fx"]
    with pytest.raises(ValueError, match="relative_delay_seconds, translation_body_m"):
        cal.load_calibration(path, require_extrinsics=True)
    path.write_text(json.dumps({"intrinsics": TRUE | {"fx": 10.0}}))
    with pytest.raises(ValueError, match="Implausible"):
        cal.load_calibration(path)


def test_printable_board(tmp_path):
    calibrate_camera.main(["board", str(tmp_path / "board.png"), "--square-mm", "45"])
    image = cv2.imread(str(tmp_path / "board.png"), cv2.IMREAD_GRAYSCALE)
    _, ids, _, _ = cv2.aruco.CharucoDetector(calibrate_camera.board(0.045)).detectBoard(cv2.resize(image, None, fx=.3, fy=.3))
    assert len(ids) == 35

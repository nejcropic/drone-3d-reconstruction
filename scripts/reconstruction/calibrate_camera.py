"""Calibrate the Tello camera offline from one recording of a printed ChArUco board.

board    write a printable board
run      intrinsics, camera-to-body transform and video delay from a recorded session
check    apply a finished calibration to a second, independent recording
flight   delay and metric agreement of a flight, from its COLMAP model; no board needed
"""

import argparse
import csv
import json
import math
from pathlib import Path

import cv2
import numpy as np

from drone_capture.capture.calibration import (_angles_deg, _fit_positions, _match, _nearest_rotation, calibrate_extrinsics,
                                               estimate_delay, load_calibration, rotation_matrix, validate_intrinsics)
from scripts.reconstruction.process_orbit import fingerprint, save, session_body
from scripts.reconstruction.synchronize_video import pose_timeline

SQUARES = (8, 6)  # columns, rows; an A3 print at 45 mm
MARKER_RATIO = 0.75
DICTIONARY = cv2.aruco.DICT_5X5_100
MIN_CORNERS = 8
MAX_INTRINSIC_RMS_PX = 1.0
MIN_COVERAGE = 0.5  # share of a 6 x 4 image grid that must contain corners


def board(square_m, squares=SQUARES):
    return cv2.aruco.CharucoBoard(squares, square_m, square_m * MARKER_RATIO,
                                  cv2.aruco.getPredefinedDictionary(DICTIONARY))


def write_board(path, square_mm, squares, dpi=300):
    from PIL import Image

    pixels = round(square_mm / 25.4 * dpi)
    image = board(1.0, squares).generateImage((pixels * squares[0], pixels * squares[1]), marginSize=0)
    page = Image.new("L", tuple(n + 2 * pixels // 3 for n in image.shape[::-1]), 255)
    page.paste(Image.fromarray(image), (pixels // 3, pixels // 3))
    page.save(path, dpi=(dpi, dpi))


def detect(session, target, *, limit):
    """Detect corners in all saved frames, then keep a time-spread, sharp subset."""
    detector = cv2.aruco.CharucoDetector(target)
    found = []
    size = None
    with (session / "frames.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = [row for row in csv.DictReader(stream) if None not in row.values()]
    for row in rows:
        image = cv2.imread(str(session / "frames" / row["filename"]), cv2.IMREAD_GRAYSCALE)
        if image is None:
            continue
        if size not in (None, image.shape[::-1]):
            raise ValueError("Calibration images must share one resolution.")
        size = image.shape[::-1]
        corners, ids, _, _ = detector.detectBoard(image)
        if ids is None or len(ids) < MIN_CORNERS:
            continue
        world, pixels = target.matchImagePoints(corners, ids)
        world = world.reshape(-1, 3)
        if np.linalg.matrix_rank(world[:, :2] - world[0, :2], tol=1e-6) < 2:
            continue
        found.append((float(row["observed_monotonic_seconds"]), row["filename"], world,
                      pixels.reshape(-1, 2), cv2.Laplacian(image, cv2.CV_32F).var()))
    if len(found) > limit:
        # Sharpest frame of each equal-count time block keeps motion diversity without blur.
        blocks = np.array_split(np.arange(len(found)), limit)
        found = [found[max(block, key=lambda i: found[i][4])] for block in blocks]
    return found, size, len(rows)


def intrinsics(found, size):
    """OPENCV model (k1 k2 p1 p2). Refuse weak image coverage or a poor fit."""
    if len(found) < 10:
        raise ValueError(f"Board found in {len(found)} usable images, need 10.")
    world = [f[2].astype(np.float32) for f in found]
    pixels = [f[3].astype(np.float32) for f in found]
    rms, camera, distortion, _, _, deviations, _, errors = cv2.calibrateCameraExtended(
        world, pixels, size, None, None, flags=cv2.CALIB_FIX_K3)
    errors = errors.ravel()
    keep = errors <= max(3 * np.median(errors), 0.3)
    if not keep.all() and keep.sum() >= 10:
        rms, camera, distortion, _, _, deviations, _, errors = cv2.calibrateCameraExtended(
            [w for w, k in zip(world, keep) if k], [p for p, k in zip(pixels, keep) if k],
            size, None, None, flags=cv2.CALIB_FIX_K3)
    points = np.vstack(pixels) / size * (6, 4)
    coverage = len({tuple(cell) for cell in np.clip(points.astype(int), 0, (5, 3))}) / 24
    k1, k2, p1, p2 = map(float, distortion.ravel()[:4])
    result = validate_intrinsics(dict(width=size[0], height=size[1], fx=float(camera[0, 0]), fy=float(camera[1, 1]),
                                      cx=float(camera[0, 2]), cy=float(camera[1, 2]), k1=k1, k2=k2, p1=p1, p2=p2))
    quality = dict(images=int(keep.sum()), rms_px=float(rms), worst_view_px=float(np.max(errors)),
                   image_coverage=coverage, std_fx_px=float(deviations.ravel()[0]),
                   std_cx_px=float(deviations.ravel()[2]))
    if rms > MAX_INTRINSIC_RMS_PX:
        raise ValueError(f"Intrinsic RMS {rms:.2f} px exceeds {MAX_INTRINSIC_RMS_PX:g} px.")
    if coverage < MIN_COVERAGE:
        raise ValueError(f"Board covered {100 * coverage:.0f} % of the image grid, need {100 * MIN_COVERAGE:.0f} %.")
    return result, quality


def camera_matrix(values):
    return (np.array([[values["fx"], 0, values["cx"]], [0, values["fy"], values["cy"]], [0, 0, 1.0]]),
            np.array([values[k] for k in ("k1", "k2", "p1", "p2")]))


def board_poses(found, values):
    """target_from_camera rotation and position for every detection with a unique PnP solution."""
    camera, distortion = camera_matrix(values)
    times, rotations, positions = [], [], []
    for stamp, _, world, pixels, _ in found:
        count, rvecs, tvecs, errors = cv2.solvePnPGeneric(world, pixels, camera, distortion, flags=cv2.SOLVEPNP_IPPE)
        errors = np.ravel(errors)
        # A nearly frontal planar target has two poses; ambiguous ones would bias the rotation fit.
        if not count or errors[0] > 2 or (count > 1 and errors[1] < 1.5 * errors[0]):
            continue
        rvec, tvec = cv2.solvePnPRefineLM(world, pixels, camera, distortion, rvecs[0], tvecs[0])
        rotation = cv2.Rodrigues(rvec)[0].T
        times.append(stamp)
        rotations.append(rotation)
        positions.append(-rotation @ tvec.ravel())
    return np.array(times), np.array(rotations), np.array(positions)


def calibrate(session, output, *, square_mm, squares=SQUARES, intrinsics_only=False, limit=80):
    session, output = Path(session).resolve(), Path(output).resolve()
    if output.exists():
        raise FileExistsError(output)
    target = board(square_mm / 1000, squares)
    found, size, count = detect(session, target, limit=limit)
    values, quality = intrinsics(found, size)
    result = {
        "schema_version": 1, "camera_model": "OPENCV", "intrinsics": values,
        "board": {"squares": list(squares), "square_mm": square_mm, "marker_ratio": MARKER_RATIO},
        "source": {"session": str(session), "frames_sha256": fingerprint(session / "frames.csv")},
        "quality": {"recorded_images": count, "intrinsics": quality},
    }
    if not intrinsics_only:
        timeline, clock = pose_timeline(session / "poses.csv")
        times, rotations, positions = board_poses(found, values)
        extrinsics, quality = calibrate_extrinsics(timeline, times, rotations, positions)
        result.update(extrinsics, pose_clock=clock, rigid_body_id=session_body(session))
        result["source"]["poses_sha256"] = fingerprint(session / "poses.csv")
        result["quality"]["extrinsics"] = quality
    output.parent.mkdir(parents=True, exist_ok=True)
    save(output, result)
    return result


def check(calibration, session, *, limit=80):
    """Scatter of the static board in world coordinates. The board never moves, so scatter is error."""
    session = Path(session)
    data = load_calibration(calibration, require_extrinsics=True, body=session_body(session))
    spec = data["board"]
    if data["source"].get("frames_sha256") == fingerprint(session / "frames.csv"):
        raise ValueError("Use a recording that was not used for the calibration.")
    found, _, _ = detect(session, board(spec["square_mm"] / 1000, tuple(spec["squares"])), limit=limit)
    times, b, c = board_poses(found, data["intrinsics"])
    timeline, _ = pose_timeline(session / "poses.csv", source_clock=data["pose_clock"] == "source")
    keep, a, p = _match(timeline, times, data["relative_delay_seconds"])
    if len(keep) < 10:
        raise ValueError(f"Only {len(keep)} images have a board and an OptiTrack pose, need 10.")
    x = rotation_matrix(data["quaternion_body_from_camera_xyzw"])
    camera = a @ x
    z = camera @ b[keep].transpose(0, 2, 1)
    # Position of the board centre, not of its corner: independent of the lever arm of angular noise.
    centre = np.array([spec["squares"][0], spec["squares"][1], 0]) * spec["square_mm"] / 2000
    world = p + a @ np.asarray(data["translation_body_m"]) + np.einsum("nij,nj->ni", z, centre - c[keep])
    spread = np.linalg.norm(world - np.median(world, axis=0), axis=1)
    mean = _nearest_rotation(z.sum(axis=0))
    angles = _angles_deg(z @ mean.T)
    return {"images": len(keep), "position_rms_m": float(np.sqrt(np.mean(spread ** 2))),
            "position_max_m": float(spread.max()), "rotation_rms_deg": float(np.sqrt(np.mean(angles ** 2)))}


def flight(session, model):
    """Compare COLMAP camera centres with OptiTrack. Diagnostic only: a flight cannot fix the offset.

    The camera offset is reported because it absorbs a real effect, but hover tilts too
    little to determine it. Use a board recording for metric extrinsics.
    """
    import pycolmap

    session = Path(session)
    with (session / "frames.csv").open(encoding="utf-8-sig", newline="") as stream:
        stamps = {r["filename"]: float(r["observed_monotonic_seconds"]) for r in csv.DictReader(stream)
                  if None not in r.values()}
    images = sorted((stamps[image.name], image.cam_from_world().inverse().matrix())
                    for image in pycolmap.Reconstruction(model).images.values() if image.name in stamps)
    times = np.array([t for t, _ in images])
    poses = np.array([m for _, m in images])
    timeline, clock = pose_timeline(session / "poses.csv")
    delay, half, rms = estimate_delay(timeline, times, poses[:, :, :3], poses[:, :, 3])
    keep, a, p = _match(timeline, times, delay)
    z, offset, scale, _, errors, condition = _fit_positions(a, p, poses[keep, :, :3], poses[keep, :, 3],
                                                            solve_offset=True)
    x = _nearest_rotation((a.transpose(0, 2, 1) @ z @ poses[keep, :, :3]).sum(axis=0))
    angles = _angles_deg((a @ x).transpose(0, 2, 1) @ (z @ poses[keep, :, :3]))
    return {"images": len(keep), "pose_clock": clock, "relative_delay_seconds": delay, "delay_95_half_width_s": half,
            "position_rms_m": rms, "position_max_m": float(errors.max()), "scale_m": scale,
            "rotation_rms_deg": float(np.sqrt(np.mean(angles ** 2))),
            "camera_axis_in_body": x[:, 2].tolist(), "weak_offset_body_m": offset.tolist(),
            "offset_condition": condition}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__, formatter_class=argparse.RawDescriptionHelpFormatter)
    commands = parser.add_subparsers(dest="command", required=True)
    make = commands.add_parser("board")
    make.add_argument("output", type=Path, help="New PNG or PDF file.")
    run = commands.add_parser("run")
    run.add_argument("session", type=Path, help="Folder with frames/, frames.csv and poses.csv.")
    run.add_argument("output", type=Path, help="New calibration.json.")
    run.add_argument("--intrinsics-only", action="store_true")
    for sub in (make, run):
        sub.add_argument("--square-mm", type=float, required=True,
                         help="Square size; for run, the size measured on the print.")
        sub.add_argument("--squares", type=int, nargs=2, default=SQUARES, metavar=("COLUMNS", "ROWS"))
    verify = commands.add_parser("check")
    verify.add_argument("calibration", type=Path)
    verify.add_argument("session", type=Path)
    recorded = commands.add_parser("flight")
    recorded.add_argument("session", type=Path)
    recorded.add_argument("model", type=Path, help="COLMAP model folder with images.bin.")
    args = parser.parse_args(argv)
    if args.command in ("board", "run") and not (math.isfinite(args.square_mm) and args.square_mm > 0):
        parser.error("--square-mm must be positive.")
    if args.command == "board":
        if args.output.exists():
            raise FileExistsError(args.output)
        write_board(args.output, args.square_mm, tuple(args.squares))
        print(f"{args.output}: print at 100 %, then measure the squares and pass the measured size to run.")
    elif args.command == "run":
        print(json.dumps(calibrate(args.session, args.output, square_mm=args.square_mm, squares=tuple(args.squares),
                                   intrinsics_only=args.intrinsics_only), indent=2))
    elif args.command == "flight":
        print(json.dumps(flight(args.session, args.model), indent=2))
    else:
        print(json.dumps(check(args.calibration, args.session), indent=2))


if __name__ == "__main__":
    main()

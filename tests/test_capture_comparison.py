import csv
from unittest.mock import patch

import cv2
import numpy as np
from PIL import Image

from drone_capture.analysis.comparison import build_comparison
from drone_capture.analysis.registration import align_images, transform_points
from drone_capture.storage import load_bgr_image, load_capture_session, load_capture_thumbnails
from drone_capture.storage.comparison import write_comparison_artifacts


def test_transform_points_applies_perspective_matrix():
    matrix = np.array([[2.0, 0.0, 10.0], [0.0, 3.0, -4.0], [0.0, 0.0, 1.0]])
    np.testing.assert_allclose(transform_points([[1, 2], [3, 4]], matrix), [[12, 2], [16, 8]])


def make_session(folder, name, pixels):
    folder.mkdir()
    path = folder / name
    Image.fromarray(cv2.cvtColor(pixels, cv2.COLOR_BGR2RGB)).save(path)
    with (folder / "capture_metadata.csv").open("w", encoding="utf-8", newline="") as stream:
        fields = ["capture_mode", "requested_photo_quality", "filename", "width", "height", "bytes",
                  "requested_at", "capture_duration_seconds", "duration_basis"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerow({"capture_mode": "photo", "requested_photo_quality": "low", "filename": name,
                         "width": pixels.shape[1], "height": pixels.shape[0], "bytes": path.stat().st_size,
                         "requested_at": "2026-10-31T20:00:00", "capture_duration_seconds": "1.0",
                         "duration_basis": "ukaz-do-prejema-JPEG"})


def test_comparison_algorithms_return_images_report_and_registration(tmp_path):
    rng = np.random.default_rng(8)
    reference = rng.integers(0, 256, (400, 500, 3), dtype=np.uint8)
    moving = cv2.warpAffine(reference, np.float32([[1, 0, 8], [0, 1, -5]]), (500, 400))
    folder_a, folder_b = tmp_path / "a", tmp_path / "b"
    make_session(folder_a, "a.png", reference)
    make_session(folder_b, "b.png", moving)
    session_a, session_b = load_capture_session(folder_a), load_capture_session(folder_b)
    transform, details = align_images(load_bgr_image(folder_a / "a.png"), load_bgr_image(folder_b / "b.png"))
    assert details["inliers"] >= 10
    np.testing.assert_allclose(transform_points([[108, 95]], transform), [[100, 100]], atol=2.0)

    with patch("drone_capture.analysis.comparison.align_images", side_effect=AssertionError("recomputed")):
        artifacts = build_comparison(
            session_a, session_b, session_a.records[0], session_b.records[0],
            load_bgr_image(folder_a / "a.png"), load_bgr_image(folder_b / "b.png"),
            contact_tiles_a=load_capture_thumbnails(session_a),
            contact_tiles_b=load_capture_thumbnails(session_b), roi=(120, 100, 100, 100),
            registration=(transform, details))
    assert artifacts.overview.size[0] > 0
    assert artifacts.contact_sheet.size == (1600, 530)
    assert artifacts.report["summary_A"][0]["count"] == 1
    assert "alignment" in artifacts.report

    output = write_comparison_artifacts(artifacts, tmp_path / "result")
    assert {path.name for path in output.iterdir()} >= {
        "overview.png", "all_images.jpg", "aligned_view.png", "detail.png", "summary.json", "README.md"}

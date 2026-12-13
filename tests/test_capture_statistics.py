import csv
from pathlib import Path
from unittest.mock import Mock

import numpy as np
from PIL import Image
import pytest

from drone_capture.analysis.statistics import analyze_capture_session, image_indicators
from drone_capture.storage import (discover_capture_folders, iter_capture_images,
                                   load_capture_session)
from drone_capture.ui.sessions import choose_capture_folder


def write_legacy_session(folder: Path, *, quality="low", filename="photo.jpg"):
    folder.mkdir(parents=True, exist_ok=True)
    Image.new("RGB", (16, 12), "red").save(folder / filename)
    fields = ["filename", "requested_quality", "width", "height", "bytes", "transfer_seconds"]
    with (folder / "capture_metrics.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerow({"filename": filename, "requested_quality": quality, "width": 16,
                         "height": 12, "bytes": 400, "transfer_seconds": 1.5})


def test_legacy_photo_csv_loads_and_analyzes_without_ui(tmp_path):
    write_legacy_session(tmp_path)
    session = load_capture_session(tmp_path)
    assert session.records[0].mode == "photo"
    assert session.records[0].photo_quality == "low"
    assert session.records[0].duration_seconds == 1.5
    result = analyze_capture_session(iter_capture_images(session))[0]
    assert result.mode == "photo"
    assert result.dimensions == ("16×12",)
    assert result.median_bytes == 400
    assert result.median_duration_seconds == 1.5


def test_unified_video_metadata_normalizes_and_keeps_mode_distinct(tmp_path):
    tmp_path.mkdir(exist_ok=True)
    Image.new("RGB", (960, 720), "blue").save(tmp_path / "frame.png")
    fields = ["capture_mode", "requested_photo_quality", "filename", "width", "height", "bytes",
              "requested_at", "capture_duration_seconds", "duration_basis"]
    with (tmp_path / "capture_metadata.csv").open("w", encoding="utf-8", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerow({"capture_mode": "video_frame", "requested_photo_quality": "not_applicable",
                         "filename": "frame.png", "width": 960, "height": 720, "bytes": 2000,
                         "requested_at": "2026-10-31T20:00:00+01:00",
                         "capture_duration_seconds": "0.001", "duration_basis": "read"})
    session = load_capture_session(tmp_path)
    result = analyze_capture_session(iter_capture_images(session))[0]
    assert result.mode == "video_frame"
    assert result.photo_quality == "n/a"
    assert result.dimensions == ("960×720",)
    assert result.median_duration_seconds == 0.001


def test_missing_images_are_reported_not_printed_or_silently_mixed(tmp_path):
    (tmp_path / "capture_metrics.csv").write_text(
        "filename,requested_quality,width,height,bytes,transfer_seconds\nmissing.jpg,low,1,1,4,1\n",
        encoding="utf-8")
    session = load_capture_session(tmp_path)
    assert session.records == ()
    assert session.missing_files == ("missing.jpg",)


def test_discovery_returns_separate_session_folders_and_ui_disables_empty(tmp_path, monkeypatch):
    selected, empty = tmp_path / "selected", tmp_path / "failed"
    write_legacy_session(selected)
    empty.mkdir()
    assert discover_capture_folders(tmp_path) == [selected, empty]
    prompt = Mock()
    prompt.return_value.ask.return_value = selected
    monkeypatch.setattr("drone_capture.ui.sessions.questionary.select", prompt)
    assert choose_capture_folder(tmp_path) == selected
    choices = prompt.call_args.kwargs["choices"]
    assert next(item for item in choices if item.value == empty).disabled


def test_image_indicators_accepts_pixels_without_terminal_or_gui():
    pixels = np.zeros((12, 16, 3), dtype=np.uint8)
    pixels[:, 8:, :] = 255
    values = image_indicators(pixels)
    assert values.contrast > 0
    assert values.edge_response > 0


def test_image_indicators_excludes_borders_and_requires_an_interior():
    pixels = np.zeros((3, 4, 3), dtype=np.uint8)
    pixels[0, 0] = 100
    pixels[1, 1] = 20
    assert image_indicators(pixels).edge_response == 50
    with pytest.raises(ValueError, match="3 × 3"):
        image_indicators(pixels[:2])


def test_analysis_keeps_distinct_duration_bases_separate():
    from drone_capture.analysis.statistics import summarize_capture_records
    from drone_capture.storage.metadata import normalize_capture_row

    image = np.zeros((12, 16, 3), dtype=np.uint8)
    photo = normalize_capture_row({
        "filename": "photo.jpg", "capture_mode": "photo", "width": "16", "height": "12",
        "bytes": "400", "capture_duration_seconds": "1.2",
        "duration_basis": "ukaz-do-prejema-JPEG",
    })
    frame = normalize_capture_row({
        "filename": "frame.png", "capture_mode": "video_frame", "width": "16", "height": "12",
        "bytes": "400", "capture_duration_seconds": "0",
        "duration_basis": "zahteva-do-branja-slicice",
    })

    result = analyze_capture_session([(photo, image), (frame, image)])
    assert [(item.mode, item.duration_basis, item.median_duration_seconds) for item in result] == [
        ("photo", "ukaz-do-prejema-JPEG", 1.2),
        ("video_frame", "zahteva-do-branja-slicice", 0.0),
    ]
    summaries = summarize_capture_records([photo, frame])
    assert [item["duration_basis"] for item in summaries] == [
        "ukaz-do-prejema-JPEG", "zahteva-do-branja-slicice",
    ]

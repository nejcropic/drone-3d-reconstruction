import csv
import importlib.util
from pathlib import Path
from unittest.mock import Mock

from PIL import Image
import pytest


@pytest.fixture
def statistics_example():
    path = Path(__file__).resolve().parents[1] / "examples/capturing/capture_statistics.py"
    spec = importlib.util.spec_from_file_location("capture_statistics_example", path)
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


def make_session(folder, csv_name="capture_metadata.csv", quality="high"):
    folder.mkdir(parents=True, exist_ok=True)
    Image.new("RGB", (8, 8), "red").save(folder / "test.jpg")
    row = {"filename": "test.jpg", "requested_quality": quality, "bytes": 500, "transfer_seconds": 1.5}
    with (folder / csv_name).open("w", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=list(row))
        writer.writeheader()
        writer.writerow(row)


def test_empty_photos_prints_help_instead_of_traceback(statistics_example, tmp_path, monkeypatch, capsys):
    monkeypatch.setattr(statistics_example, "PHOTO_DIR", tmp_path)
    statistics_example.main()
    assert "Ni meritev" in capsys.readouterr().out


def test_questionary_selects_one_session_and_disables_empty_folders(statistics_example, tmp_path, monkeypatch, capsys):
    chosen, other, empty = tmp_path / "selected", tmp_path / "other", tmp_path / "failed"
    make_session(chosen)
    make_session(other, quality="low")
    empty.mkdir()
    prompt = Mock()
    prompt.return_value.ask.return_value = chosen
    monkeypatch.setattr(statistics_example.questionary, "select", prompt)
    monkeypatch.setattr(statistics_example, "PHOTO_DIR", tmp_path)
    statistics_example.main()
    output = capsys.readouterr().out
    assert "photo" in output
    assert "high" in output
    assert "low" not in output
    choices = prompt.call_args.kwargs["choices"]
    assert {choice.value for choice in choices} == {chosen, other, empty}
    assert next(choice for choice in choices if choice.value == empty).disabled


def test_legacy_root_metrics_can_be_selected(statistics_example, tmp_path, monkeypatch):
    make_session(tmp_path, "capture_metrics.csv")
    prompt = Mock()
    prompt.return_value.ask.return_value = tmp_path
    monkeypatch.setattr(statistics_example.questionary, "select", prompt)
    assert statistics_example.select_capture_folder(tmp_path) == tmp_path


def test_cancelled_selection_does_not_analyze(statistics_example, tmp_path, monkeypatch):
    make_session(tmp_path / "session")
    prompt = Mock()
    prompt.return_value.ask.return_value = None
    monkeypatch.setattr(statistics_example.questionary, "select", prompt)
    monkeypatch.setattr(statistics_example, "PHOTO_DIR", tmp_path)
    analysis = Mock()
    monkeypatch.setattr(statistics_example, "image_indicators", analysis)
    statistics_example.main()
    analysis.assert_not_called()


def test_unified_video_csv_is_grouped_separately(statistics_example, tmp_path):
    session = tmp_path / "series"
    session.mkdir()
    image = Image.new("RGB", (960, 720), "blue")
    image.save(session / "frame.png")
    with (session / "capture_metadata.csv").open("w", newline="", encoding="utf-8") as stream:
        fields = ["capture_mode", "requested_photo_quality", "filename", "width", "height",
                  "bytes", "requested_at", "capture_duration_seconds", "duration_basis"]
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerow({"capture_mode": "video_frame", "requested_photo_quality": "not_applicable",
                         "filename": "frame.png", "width": 960, "height": 720, "bytes": 1000,
                         "requested_at": "2026-10-31T19:00:00", "capture_duration_seconds": "0.01",
                         "duration_basis": "zahteva-do-branja-slicice"})

    grouped = statistics_example._read_records(session / "capture_metadata.csv")
    assert list(grouped) == [("video_frame", "n/a")]
    assert grouped[("video_frame", "n/a")][0]["dimensions"] == "960×720"
    assert grouped[("video_frame", "n/a")][0]["duration"] == 0.01

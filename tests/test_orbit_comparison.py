import csv
from pathlib import Path
import runpy
from types import SimpleNamespace
from xml.etree import ElementTree

import pytest
import questionary

analysis = runpy.run_path(str(Path(__file__).resolve().parents[1] / "analysis.py"))


def write_csv(path, rows):
    path.parent.mkdir(parents=True, exist_ok=True)
    with path.open("w", encoding="utf-8", newline="") as stream:
        writer = csv.writer(stream)
        writer.writerows(rows)


def save_session(folder, *, offset=0, bad_capture=False):
    write_csv(folder / "flight.csv", [
        ("elapsed", "tracking_valid", "pose_age", "x", "y", "z", "yaw",
         "x_ref", "y_ref", "z_ref", "yaw_ref", "radial_error"),
        (0, True, 0.004, offset, 1.03, 0.04, 179, offset, 1, 0, -179, 0.04),
        (1, False, "", "", "", "", "", offset, 1, 1, 0, ""),
        (3, True, 0.008, offset, 1.03, 2.04, -179, offset, 1, 2, 179, -0.04),
    ])
    write_csv(folder / "capture_metadata.csv", [
        ("circle_elapsed_s", "filename", "write_success", "actual_orbit_progress_deg", "accepted", "reason"),
        (0, "first.jpg", True, 350, True, ""),
        (1, "", False, 0, False, "tracking lost"),
        (2 if bad_capture else 3, "last.jpg", True, 10, True, ""),
    ])


def select_sessions(monkeypatch):
    monkeypatch.setattr(questionary, "checkbox", lambda prompt, *, choices:
                        SimpleNamespace(ask=lambda: [choice.value for choice in choices]))


def test_analysis_menu_compares_sessions_and_exports_charts(monkeypatch, tmp_path, capsys):
    orbit_root = tmp_path / "data" / "orbits"
    save_session(orbit_root / "osnovni")
    save_session(orbit_root / "izboljšani", offset=2)
    select_sessions(monkeypatch)
    selected = iter(["Primerjava obletov", "Izhod"])
    monkeypatch.setattr(questionary, "select", lambda prompt, *, choices:
                        SimpleNamespace(ask=lambda: next(selected)))

    analysis["main"](tmp_path)

    [report] = (tmp_path / "data" / "analysis").glob("orbits_*")
    assert str(report) in capsys.readouterr().out
    with (report / "summary.csv").open(encoding="utf-8-sig", newline="") as stream:
        rows = {row["session"]: row for row in csv.DictReader(stream)}
    assert set(rows) == {"osnovni", "izboljšani"}
    row = rows["osnovni"]
    assert float(row["position_rmse_m"]) == pytest.approx(0.05)
    assert float(row["yaw_rmse_deg"]) == pytest.approx(2.0)
    assert float(row["radial_rmse_m"]) == pytest.approx(0.04)
    assert float(row["tracking_valid_fraction"]) == pytest.approx(2 / 3)
    assert float(row["longest_invalid_s"]) == pytest.approx(2.0)
    assert float(row["capture_span_s"]) == pytest.approx(3.0)
    assert float(row["max_circular_gap_deg"]) == pytest.approx(340.0)
    assert row["usable_images"] == "2"
    with (report / "captures.csv").open(encoding="utf-8-sig", newline="") as stream:
        first, rejected, *_ = [row for row in csv.DictReader(stream) if row["session"] == "osnovni"]
    assert first["pose_age_s"] == "0.004"
    assert float(first["y_m"]) == pytest.approx(1.03)
    assert rejected["y_m"] == ""
    assert rejected["reason"] == "tracking lost"
    assert rejected["tracking_valid"] == "False"
    for name in ("trajectory_xz.svg", "errors_over_time.svg"):
        path = report / name
        assert ElementTree.parse(path).getroot().tag.endswith("}svg")
        assert "izboljšani" in path.read_text(encoding="utf-8")


def test_orbit_comparison_reports_unmatched_time_before_creating_output(monkeypatch, tmp_path, capsys):
    save_session(tmp_path / "data/orbits/osnovni", bad_capture=True)
    select_sessions(monkeypatch)
    analysis["compare_orbits"](tmp_path)
    assert "2" in capsys.readouterr().err
    assert not (tmp_path / "data/analysis").exists()


def test_orbit_menu_saves_trajectory_beside_session(monkeypatch, tmp_path):
    pytest.importorskip("plotly")
    session = tmp_path / "data/orbits/osnovni"
    save_session(session)
    select_sessions(monkeypatch)

    analysis["compare_orbits"](tmp_path)

    graph = session / "trajectory.html"
    assert "Plotly.newPlot" in graph.read_text(encoding="utf-8")
    graph.write_text("existing graph", encoding="utf-8")
    analysis["compare_orbits"](tmp_path)
    assert graph.read_text(encoding="utf-8") == "existing graph"

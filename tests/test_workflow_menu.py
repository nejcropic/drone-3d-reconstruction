import json
import subprocess
from pathlib import Path

import pytest

from drone_capture.ui import workflow_menu as menu


def prompts(monkeypatch, *, texts=(), selections=()):
    t, s = iter(texts), iter(selections)
    monkeypatch.setattr(menu, "text", lambda *a, **k: next(t))
    monkeypatch.setattr(menu, "select", lambda *a, **k: next(s))


def test_basic_image_menu_uses_locked_environment_and_safe_arguments(tmp_path, monkeypatch):
    (tmp_path / "my photos").mkdir()
    prompts(monkeypatch, texts=["tmp/model", '"my photos"', "5", "", ""],
            selections=["Mapa fotografij", "Osnovni – COLMAP in dataset"])
    command = menu.reconstruction_command(tmp_path)
    assert command[:7] == ["uv", "run", "--locked", "--with", "pycolmap==4.2.1", "python", "-m"]
    assert command[7:] == ["scripts.reconstruction.process_orbit", str(tmp_path / "my photos"), str(tmp_path / "tmp/model"),
                            "--profile", "basic", "--stride", "5", "--strategy", "views", "--selection-delay", "0.0",
                            "--images-only"]
    assert not (tmp_path / "tmp/model").exists()


def test_resume_preserves_selection(tmp_path, monkeypatch):
    source = tmp_path / "session"
    source.mkdir()
    work = tmp_path / "work"
    work.mkdir()
    (work / "workflow.json").write_text(json.dumps({"input": {"source": str(source), "images_only": False,
        "stride": 3, "selection_delay_seconds": .04, "strategy": "interval"}}))
    prompts(monkeypatch, texts=["work", ""], selections=["Vizualni – Gaussian splatting"])
    command = menu.reconstruction_command(tmp_path)
    assert command[-8:] == ["--profile", "visual", "--stride", "3", "--strategy", "interval", "--selection-delay", "0.04"]
    assert str(source) in command and "--images-only" not in command


def test_metric_profile_requires_explicit_values(tmp_path, monkeypatch):
    (tmp_path / "session").mkdir()
    prompts(monkeypatch, texts=["work", "session", "1", "camera.json", "tests", "-1 -1 0 1 1 1", ".1 .2 .3", "0.3", "mesh.ply"],
            selections=["Fizični zajem", "Osnovna – enakomeren razmik (baseline)", "Metrični – mesh in MuJoCo"])
    command = menu.reconstruction_command(tmp_path)
    assert "mujoco==3.3.7" in command and "coacd" in command
    assert command[command.index("--strategy") + 1] == "interval"
    assert command[command.index("--calibration") + 1] == str(tmp_path / "camera.json")
    assert command[command.index("--holdout") + 1] == str(tmp_path / "tests")
    assert "--selection-delay" not in command  # the calibration carries the measured delay
    assert command[command.index("--bounds") + 1:command.index("--size-m")] == ["-1.0", "-1.0", "0.0", "1.0", "1.0", "1.0"]
    assert command[-4:] == ["--known-height-m", "0.3", "--mesh", str(tmp_path / "mesh.ply")]


def test_cancel_and_invalid_inputs_never_launch(tmp_path, monkeypatch):
    def fail(*a, **k):
        pytest.fail("unexpected subprocess")

    monkeypatch.setattr(subprocess, "run", fail)
    def cancel(*a, **k):
        raise menu.Cancelled
    monkeypatch.setattr(menu, "text", cancel)
    (tmp_path / "config.yaml").write_text("{}")
    menu.reconstruction_menu(tmp_path)
    menu.comparison_menu(tmp_path)
    prompts(monkeypatch, texts=["work", "missing", "1"], selections=["Mapa fotografij"])
    menu.reconstruction_menu(tmp_path)


@pytest.mark.parametrize("hold", [False, True])
def test_compare_menu_dispatch(tmp_path, monkeypatch, hold):
    for name in ("first", "second session"):
        (tmp_path / name).mkdir()
    prompts(monkeypatch, texts=['first; "second session"', "report"])
    calls = []
    monkeypatch.setattr(subprocess, "run", lambda command, **kw: calls.append((command, kw)))
    menu.comparison_menu(tmp_path, hold=hold)
    command, kwargs = calls[0]
    assert kwargs == {"cwd": tmp_path, "check": True}
    assert command[1:5] == ["-m", "scripts.diagnostics.analyze_hold_trials" if hold else "scripts.reconstruction.compare_workflows",
                             str(tmp_path / "first"), str(tmp_path / "second session")]
    assert command[5:] == ([] if hold else ["--output", str(tmp_path / "report")])


def test_bad_numeric_input():
    with pytest.raises(ValueError):
        menu.numbers("1 nan 3", 3)


def test_visual_menu_configures_quick_training(tmp_path, monkeypatch):
    (tmp_path / "photos").mkdir()
    prompts(monkeypatch, texts=["work", "photos", "1", "", "", "1000"],
            selections=["Mapa fotografij", "Vizualni – Gaussian splatting"])
    command = menu.reconstruction_command(tmp_path)
    assert command[-2:] == ["--train-iterations", "1000"]


def test_strategy_menu_passes_both_groups_and_stops_on_a_missing_folder(tmp_path, monkeypatch):
    calls = []
    monkeypatch.setattr(subprocess, "run", lambda command, **k: calls.append(command[1:]))
    for name in ("b1", "b2", "i1"):
        (tmp_path / name).mkdir()
    groups = {"--baseline": "baseline", "--improved": "improved"}
    prompts(monkeypatch, texts=["b1; b2", "i1", "tmp/out"])
    menu.session_tool_menu(tmp_path, "tool", groups, "output", "strategies")
    assert calls == [["-m", "tool", "--baseline", str(tmp_path / "b1"), str(tmp_path / "b2"),
                      "--improved", str(tmp_path / "i1"), "--output", str(tmp_path / "tmp/out")]]
    prompts(monkeypatch, texts=["b1; missing"])
    menu.session_tool_menu(tmp_path, "tool", groups, "output", "strategies")
    assert len(calls) == 1

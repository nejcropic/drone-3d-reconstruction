import csv
from pathlib import Path
import runpy
import shutil
import subprocess
from types import SimpleNamespace

import pytest
import questionary


ROOT = Path(__file__).resolve().parents[1]


def choose(monkeypatch, *selections):
    remaining = iter(selections)

    def select(prompt, *, choices):
        selection = next(remaining)
        assert selection is None or selection in choices
        return SimpleNamespace(ask=lambda: selection)

    monkeypatch.setattr(questionary, "select", select)


@pytest.mark.parametrize(("script", "label", "module"), [
    ("measurement.py", "Preveri stanje Tella – na tleh", "examples.capturing.check_drone_status"),
    ("measurement.py", "Kalibriraj OptiTrack – odziv FB in LR (SDK LET)", "examples.drone.optitrack_calibration"),
    ("measurement.py", "Preizkus OptiTrack – premik 10 cm in pristanek (SDK LET)", "examples.drone.optitrack_step"),
    ("analysis.py", "Statistika zajema", "examples.capturing.capture_statistics"),
])
def test_menu_runs_existing_tool_from_repo_root_and_returns(monkeypatch, tmp_path, script, label, module):
    monkeypatch.chdir(tmp_path)
    choose(monkeypatch, label, "Izhod")
    calls = []

    def run(command, *, cwd, stdout, check, env):
        assert stdout is None
        assert env is None
        calls.append((command[1:], cwd, check))

    monkeypatch.setattr(subprocess, "run", run)
    runpy.run_path(str(ROOT / script), run_name="__main__")

    assert calls == [(["-m", module], ROOT, True)]


def test_trajectory_menu_saves_csv_and_reports_its_path(monkeypatch, tmp_path, capsys):
    (tmp_path / "config.yaml").write_text(
        "trajectory: {pattern: stacked_circles, center_xz_m: [0, 0], radius_m: 1, "
        "heights_y_m: [0.6, 1.0], view_count: 12}\n", encoding="utf-8",
    )
    example = Path("examples/drone/plan_capture_trajectory.py")
    (tmp_path / example).parent.mkdir(parents=True)
    shutil.copyfile(ROOT / example, tmp_path / example)
    choose(monkeypatch, "Načrt poti v CSV – brez povezave", "Izhod")
    script = runpy.run_path(str(ROOT / "measurement.py"))
    script["main"](tmp_path)

    [output] = (tmp_path / "data" / "trajectory").glob("*.csv")
    with output.open(encoding="utf-8", newline="") as stream:
        assert sum(row["capture"] == "1" for row in csv.DictReader(stream)) == 12
    assert str(output) in capsys.readouterr().out


def test_measurement_menu_can_switch_logging_for_following_tools(monkeypatch, tmp_path):
    tool = "Preveri stanje Tella – na tleh"
    settings = "Nivo logiranja v terminalu"
    choose(monkeypatch, settings, "DEBUG – podrobnosti", tool,
           settings, "INFO – pomembni koraki", tool, "Izhod")
    levels = []

    def run(command, *, cwd, stdout, check, env):
        assert command[1:] == ["-m", "examples.capturing.check_drone_status"]
        levels.append(env["DRONE_CAPTURE_LOG_LEVEL"])

    monkeypatch.setattr(subprocess, "run", run)
    script = runpy.run_path(str(ROOT / "measurement.py"))
    script["main"](tmp_path)

    assert levels == ["DEBUG", "INFO"]


def test_failed_tool_reports_exit_code_and_cancel_leaves_menu(monkeypatch, capsys):
    choose(monkeypatch, "Statistika zajema", None)

    def run(command, **kwargs):
        raise subprocess.CalledProcessError(7, command)

    monkeypatch.setattr(subprocess, "run", run)
    runpy.run_path(str(ROOT / "analysis.py"), run_name="__main__")

    assert "izhodna koda 7" in capsys.readouterr().err

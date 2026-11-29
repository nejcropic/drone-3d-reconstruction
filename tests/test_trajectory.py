import csv
import io
import math
from pathlib import Path
import runpy

import pytest
import yaml

SCRIPT = Path(__file__).resolve().parents[1] / "examples" / "drone" / "plan_capture_trajectory.py"

@pytest.fixture
def plan(tmp_path, monkeypatch, capsys):
    monkeypatch.chdir(tmp_path)

    def run(pattern, heights, view_count=48):
        settings = dict(pattern=pattern, center_xz_m=[2, -3], radius_m=1.5,
                        heights_y_m=heights, view_count=view_count)
        Path("config.yaml").write_text(yaml.safe_dump({"trajectory": settings}), encoding="utf-8")
        runpy.run_path(str(SCRIPT), run_name="__main__")
        return list(csv.DictReader(io.StringIO(capsys.readouterr().out)))

    return run


@pytest.mark.parametrize("pattern", ["stacked_circles", "vertical_zigzag"])
def test_plan_preserves_radius_and_photo_count(plan, pattern):
    rows = plan(pattern, [0.5, 0.8, 1.2])

    assert sum(row["capture"] == "1" for row in rows) == 48
    assert len({(row["x_m"], row["y_m"], row["z_m"]) for row in rows if row["capture"] == "1"}) == 48
    for row in rows:
        dx, dz = float(row["x_m"]) - 2, float(row["z_m"]) + 3
        assert math.hypot(dx, dz) == pytest.approx(1.5)
        assert float(row["look_x"]) == pytest.approx(-dx / 1.5, abs=1e-6)
        assert float(row["look_z"]) == pytest.approx(-dz / 1.5, abs=1e-6)


@pytest.mark.parametrize(("pattern", "levels", "end_y"), [
    ("stacked_circles", [0.5, 0.8, 1.2], 1.2),
    ("vertical_zigzag", [0.5, 0.8, 1.2, 0.8, 0.5], 0.5),
])
def test_plan_joins_levels_vertically(plan, pattern, levels, end_y):
    rows = plan(pattern, [0.5, 0.8, 1.2])
    sweeps = [float(rows[0]["y_m"])]
    for previous, current in zip(rows, rows[1:]):
        if current["y_m"] != previous["y_m"]:
            assert (current["x_m"], current["z_m"]) == (previous["x_m"], previous["z_m"])
        else:
            height = float(current["y_m"])
            if height != sweeps[-1]:
                sweeps.append(height)
    if sweeps[-1] != end_y:
        sweeps.append(float(rows[-1]["y_m"]))
    assert sweeps == levels
    assert (rows[-1]["x_m"], rows[-1]["z_m"]) == (rows[0]["x_m"], rows[0]["z_m"])


def test_single_height_is_a_closed_circle(plan):
    rows = plan("vertical_zigzag", [0.8], 12)

    assert len(rows) == 13
    assert {float(row["y_m"]) for row in rows} == {0.8}
    assert rows[-1]["capture"] == "0"
    assert rows[0]["x_m"] == rows[-1]["x_m"]
    assert rows[0]["z_m"] == rows[-1]["z_m"]


@pytest.mark.parametrize("heights", [[], [0.8, 0.5], [0.5, 0.5], [True], [math.inf]])
def test_invalid_heights_are_rejected(plan, heights):
    with pytest.raises(SystemExit, match="heights_y_m"):
        plan("stacked_circles", heights)


def test_photo_count_must_cover_all_legs(plan):
    with pytest.raises(SystemExit, match="view_count"):
        plan("vertical_zigzag", [0.5, 0.8, 1.2], 3)

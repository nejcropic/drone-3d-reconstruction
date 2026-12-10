from runpy import run_path

import pytest


@pytest.mark.parametrize(
    ("positions", "expected"),
    [
        ([], None),
        ([(0, 0, 0)], None),
        ([(0, 0, 0), (0, 0.01, 0)], 0.01),
        ([(0, 0, 0), (0, 0.5, 0), (0, 0, 0)], 0.5),
    ],
)
def test_recording_excursion(positions, expected):
    recorder = run_path("examples/optitrack/record_optitrack.py")
    assert recorder["_max_displacement"](positions) == expected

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


def test_trajectory_preserves_tracking_gaps():
    pytest.importorskip("plotly")
    recorder = run_path("examples/optitrack/record_optitrack.py")
    figure = recorder["_trajectory_figure"](
        [(0.0, (1, 2, 3)), (0.1, None), (0.2, (4, 5, 6))]
    )
    trace = figure.data[0]
    assert tuple(trace.x) == (1, None, 4)
    assert tuple(trace.y) == (2, None, 5)
    assert tuple(trace.z) == (3, None, 6)
    assert trace.connectgaps is False
    assert figure.layout.scene.camera.up.y == 1
    assert figure.layout.scene.aspectmode == "data"

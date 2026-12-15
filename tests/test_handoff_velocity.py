import numpy as np
import pytest

from scripts.handoff_velocity import PoseHistory
from scripts.compare_hold_controllers import Controller, Initial, Plant, simulate
from scripts.benchmark_handoff_velocity import history, SENSORS


def populate(h, *, start=0., body=15, session=1):
    for i in range(26):
        t = start + i * 0.01
        h.add(t, (1 + 0.2 * t, 0.9 + 0.1 * t, 2 - 0.1 * t), body=body, session=session, frame=i)


def test_constant_velocity_and_height():
    h = PoseHistory()
    populate(h)
    e = h.estimate(0.25)
    assert e.velocity_xyz_m_s == pytest.approx((0.2, 0.1, -0.1))
    assert e.position_xyz_m == pytest.approx((1.05, 0.925, 1.975))
    assert e.residual_rms_m < 1e-12


@pytest.mark.parametrize('kind', ['invalid', 'changed_body', 'changed_session', 'gap', 'reordered'])
def test_discontinuities_reset_history(kind):
    h = PoseHistory()
    populate(h)
    h.add(0.5 if kind == 'gap' else 0.26, (1., 1., 1.), body=16 if kind == 'changed_body' else 15,
          session=2 if kind == 'changed_session' else 1, frame=1 if kind == 'reordered' else 26,
          valid=kind != 'invalid')
    assert h.estimate(0.5 if kind == 'gap' else 0.26) is None


def test_stale_and_duplicate():
    h = PoseHistory()
    populate(h)
    h.add(0.25, (1.05, 0.925, 1.975), body=15, session=1, frame=26)
    assert h.estimate(0.25).samples == 26
    assert h.estimate(0.36) is None
    assert h.estimate(0.24) is None


def test_loss_no_estimate():
    i = Initial('fb_example', (0.25, 0.), (0.21, 0.))
    assert history(i, SENSORS[-1], 0.25, 42) is None


def test_measured_initialization_matches_ideal_given_exact_velocity():
    p = Plant('nominal')
    i = Initial('fb_example', (0.25, 0.), (0.10, 0.))
    a = simulate(p, i, Controller('same', 20, 8, warm=True), target_xz=(0., 0.))
    b = simulate(p, i, Controller('same', 20, 8), target_xz=(0., 0.), initial_velocity_estimate=i.velocity)
    assert a == b
    with pytest.raises(ValueError):
        simulate(p, i, Controller('bad', 20, 8), initial_velocity_estimate=(np.nan, 0))

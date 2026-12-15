import numpy as np
import pytest

from scripts.compare_hold_controllers import Controller, Initial, Plant, simulate
from scripts.compare_takeoff_recovery import handoff, launch_reference, study


def test_reference_above_table_not_world_origin():
    assert launch_reference((1., 0.9, 2.), 0.8) == pytest.approx((1., 1.7, 2.))
    r = handoff((1., 0.9, 2.), (1.25, 1.2, 2.), 0.8)
    assert r['relative_height_m'] == pytest.approx(0.3)
    assert r['error_xyz_m'] == pytest.approx((-0.25, 0.5, 0.))
    assert not r['existing_height_bound_ok']


def test_bad_reference():
    with pytest.raises(ValueError):
        launch_reference((1., np.nan, 2.), 0.8)


def test_airborne_hold_vs_launch_return():
    p = Plant('nominal')
    i = Initial('displaced', (0.25, 0.), (0., 0.))
    c = Controller('PD', 20, 8, warm=True)
    hold = simulate(p, i, c, duration_s=12.)
    back = simulate(p, i, c, target_xz=(0., 0.), duration_s=12.)
    assert hold['initial_error_m'] == hold['final_error_m'] == 0
    assert back['initial_error_m'] == pytest.approx(0.25)
    assert back['final_error_m'] < 0.05
    assert back['stable_at_end']
    assert back['first_boundary_crossing_s'] is None


def test_study_preserves_failed_cases():
    r = study()
    assert len(r['results']) == 6 * 8 * 2 * 2
    assert r['flight_validated'] is False
    assert all(not row['reached_launch_region'] for row in r['results'] if row['first_boundary_crossing_s'] is not None)

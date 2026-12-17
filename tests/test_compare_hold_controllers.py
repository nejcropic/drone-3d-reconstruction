import math

import numpy as np
import pytest

from scripts.diagnostics.compare_hold_controllers import Controller, Initial, Plant, command, simulate, study


def test_neutral_matches_analytic_decay():
    plant = Plant('analytic', drift=(0.02, 0.0))
    initial = Initial('moving', (0., 0.), (0.1, 0.))
    row = simulate(plant, initial, Controller('neutral', 0))
    displacement = 0.02 * 4 + 0.08 * plant.tau * (1 - math.exp(-4 / plant.tau))
    assert row['final_error_m'] == pytest.approx(displacement)
    assert row['final_speed_m_s'] == pytest.approx(0.02 + 0.08 * math.exp(-4 / plant.tau))


def test_zero_state_stays_zero():
    row = simulate(Plant('nominal'), Initial('zero', (0., 0.), (0., 0.)), Controller('PD', 20, 8))
    assert row['rmse_m'] == row['final_speed_m_s'] == 0
    assert row['first_boundary_crossing_s'] is None


def test_command_common_scaling_and_antiwindup():
    u, integral = command(np.array([1., 0.5]), np.zeros(2), np.zeros(2), Controller('PI', 15, ki=2))
    assert tuple(u) == (4, 2)
    assert tuple(integral) == (0, 0)


def test_warm_velocity_not_a_guarantee_of_no_crossing():
    initial = Initial('near', (0.49, 0.), (0.21, 0.))
    row = simulate(Plant('nominal'), initial, Controller('warm', 20, 8, warm=True))
    assert row['first_boundary_crossing_s'] < 0.1


def test_study_is_offline_and_retains_all_cases():
    report = study()
    assert report['flight_validated'] is False
    assert len(report['results']) == 6 * 5 * 12
    assert sum(s['cases'] for s in report['summaries']) == len(report['results'])
    assert all(0 <= r['saturation_fraction'] <= 1 for r in report['results'])


def test_rc_cap_and_saturation_follow_controller():
    initial = Initial('far', (0.3, 0.), (0., 0.))
    narrow = simulate(Plant('nominal'), initial, Controller('PD', 20, 8, cap=4), target_xz=(0., 0.))
    wide = simulate(Plant('nominal'), initial, Controller('PD', 20, 8, cap=8), target_xz=(0., 0.))
    assert narrow['saturation_fraction'] > 0 and wide['saturation_fraction'] < narrow['saturation_fraction']
    assert wide['final_error_m'] < narrow['final_error_m']


def test_deadband_removes_small_commands_only():
    initial = Initial('offset', (0.15, 0.), (0., 0.))
    # P20 at 0.15 m requests -3: inside a +/-4 deadband the aircraft only drifts.
    dead = simulate(Plant('dead', deadband=4), initial, Controller('P20', 20), target_xz=(0., 0.))
    assert dead['final_error_m'] == pytest.approx(.15)
    assert simulate(Plant('live'), initial, Controller('P20', 20), target_xz=(0., 0.))['final_error_m'] < .1


def test_authority_grid_cap4_cannot_contain_recorded_drift():
    from scripts.diagnostics.compare_hold_controllers import authority
    rows = authority()
    assert len(rows) == 3 * 12
    cap4 = [r for r in rows if r['controller'].endswith('_cap4')]
    assert all(r['final_error_m'] > 0.3 for r in cap4)
    # Only with integral action and RC beyond the drift-cancelling level does the model hold.
    best = next(r for r in rows if r['plant'] == 'fb_fit_isotropic_assumption'
                and r['controller'] == 'PID20_8_10_cap12')
    assert best['final_error_m'] < 0.1

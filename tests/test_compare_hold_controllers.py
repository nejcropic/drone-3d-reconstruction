import math

import numpy as np
import pytest

from scripts.compare_hold_controllers import Controller, Initial, Plant, command, simulate, study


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

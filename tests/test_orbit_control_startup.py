"""Run the physical-orbit control callback against the documented Tello response model.

The plant is the FB+10 fit of 15 Dec (first order, delay) with the 17 Dec
takeoff drift. LR variants cover the unverified hypotheses. This exercises
orchestration and control logic offline; it is not physical evidence.
"""
import math

import pytest

from drone_capture.flight.horizontal_hold_math import FIT_GAIN
from scripts.flight import physical_orbit as orbit
from scripts.simulation.physical_orbit_sim import Plant, SimulatedFlight

DRIFT = 0.085  # m/s, 17 Dec takeoff hover


def simulated(*, launch_r=.8, options=None, strategy="baseline", **plant):
    return SimulatedFlight(Plant(**{"drift": DRIFT} | plant), options={"speed_m_s": .03} | (options or {}),
                           launch_radius=launch_r, strategy=strategy)


@pytest.mark.parametrize("plant", ["fb_fit_both_axes", "lr_deadband_4", "lr_twice_fb"])
def test_handoff_settles_and_completes_one_orbit(plant):
    # With a dead band the tangential share of the takeoff drift would reach the volume edge
    # before LR acts; there the radial drift loads LR only once the orbit has turned 90 deg.
    options = {"lr_deadband_4": dict(deadband=4, drift_direction=0),
               "lr_twice_fb": dict(lr_gain=2 * FIT_GAIN)}.get(plant, {})
    flight = simulated(**options)
    flight.run()
    phases = [row[3] for row in flight.rows]
    assert phases[0] == 'stabilize' and phases[-1] == 'orbit'
    assert [p for i, p in enumerate(phases) if not i or p != phases[i - 1]] == ['stabilize', 'approach', 'orbit']
    handoff = flight.result['launch_handoff']
    # The reference begins at the measured drifted pose with the measured velocity.
    assert handoff['reference']['position'] == pytest.approx(handoff['airborne_xyz_m'])
    assert math.hypot(handoff['velocity_xyz_m_s'][0], handoff['velocity_xyz_m_s'][2]) == pytest.approx(DRIFT, rel=.02)
    # The handoff brakes the measured drift without a saturated step.
    assert max(max(abs(c.lr), abs(c.fb)) for c in flight.commands[:5]) < flight.options["controller"]["rc_limit"] / 2
    assert all(max(map(abs, c.channels)) <= flight.options["controller"]["rc_limit"] for c in flight.commands)
    assert flight.result['reference_completed'] and abs(flight.result['measured_sweep_deg']) >= 360
    assert ('launch_stabilization_finished',) in flight.events
    radii = flight.radii()
    assert min(radii) > .15 + .22
    orbit_errors = [row[15] for row in flight.rows if row[3] == 'orbit']
    assert max(orbit_errors) < orbit.TRACKING_PAUSE_M + .02


def test_drift_beyond_lr_authority_lands_before_the_orbit():
    # LR at 0.2 of the FB fit gives 5 cm/s at the RC cap, below the 6 cm/s tangential drift.
    flight = simulated(lr_gain=.2 * FIT_GAIN, drift_direction=45)
    with pytest.raises(RuntimeError, match='launch_not_stabilized|projected_touchdown|tracking'):
        flight.run()
    assert not flight.result['reference_completed']
    assert 'orbit' not in {row[3] for row in flight.rows}
    assert min(flight.radii()) > .15 + .22


def test_drift_beyond_lr_authority_during_the_orbit_waits_then_lands():
    # FB holds the radial takeoff drift; once the orbit turns it tangential, LR at the cap is too weak.
    # LR at 0.3 of the FB fit gives 7.8 cm/s at the RC cap, below the 8.5 cm/s drift.
    flight = simulated(lr_gain=.3 * FIT_GAIN, drift_direction=0)
    with pytest.raises(RuntimeError, match='tracking_stalled|tracking_error'):
        flight.run()
    assert 'wait' in {row[-1] for row in flight.rows} and 'orbit' in {row[3] for row in flight.rows}
    assert not flight.result['reference_completed']
    assert min(flight.radii()) > .15 + .22


def test_accepted_takeoff_drift_skips_predicted_touchdown():
    # Close to the edge the disc rule lands at handoff; the explicit option flies the orbit.
    flight = simulated(launch_r=1.)
    with pytest.raises(RuntimeError, match='projected_touchdown'):
        flight.run()
    flight = simulated(launch_r=1.)
    flight.result['accept_takeoff_drift'] = True
    flight.run()
    assert flight.result['reference_completed'] and abs(flight.result['measured_sweep_deg']) >= 360


def test_drift_towards_the_object_lands_at_handoff():
    flight = simulated(drift_direction=180)
    with pytest.raises(RuntimeError, match='projected_touchdown'):
        flight.run()
    assert not flight.commands


def test_tracking_loss_during_startup_aborts_before_next_command():
    flight = simulated()
    flight.loss_at = 5.48
    with pytest.raises(RuntimeError, match='Tracking lost during launch stabilization'):
        flight.run()
    assert len(flight.commands) == 10
    assert not flight.result['reference_completed']


def test_no_time_for_one_orbit_prevents_rc():
    flight = simulated()
    flight.result['flight_budget_s'] = 100.
    with pytest.raises(TimeoutError, match='Insufficient time'):
        flight.run()
    assert not flight.commands

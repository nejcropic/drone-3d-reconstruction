"""Run the physical-orbit control callback against the documented Tello response model.

The plant is the FB+10 fit of 15 Dec (first order, delay) with the 17 Dec
takeoff drift. LR variants cover the unverified hypotheses. This exercises
orchestration and control logic offline; it is not physical evidence.
"""
import math
from collections import deque
from types import SimpleNamespace

import pytest

from drone_capture.flight.optitrack_hold import _read_pose
from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
from scripts.flight import physical_orbit as orbit
from drone_capture.flight.horizontal_hold_math import FIT_DELAY, FIT_GAIN, FIT_TAU
from drone_capture.flight.orbit_launch import OrbitTakeoffHistory

DRIFT = 0.085  # m/s, 17 Dec takeoff hover
SUBSTEPS = 10


def outward(degrees):
    """Unit drift direction from the diagonal launch point, rotated from radially outward."""
    a = math.radians(45 + degrees)
    return math.cos(a), math.sin(a)


class FakeFlight:
    """20 Hz RC loop, 100 Hz poses; LR/FB/UD/yaw act through the modelled response."""

    def __init__(self, monkeypatch, *, lr_gain=FIT_GAIN, deadband=0, drift_dir=outward(30), launch_r=.8):
        self.lr_gain, self.deadband = lr_gain, deadband
        self.drift = (DRIFT * drift_dir[0], DRIFT * drift_dir[1])
        self.now = 0.
        self.frame = 1
        # Launch outside the ring on the volume diagonal, nose towards the object.
        c = launch_r / math.sqrt(2)
        self.xyz = [c, .05, c]
        self.yaw = math.degrees(math.atan2(c, -c))
        self.velocity = [0., 0., 0.]  # world x, y, z
        self.yaw_rate = 0.
        self.delayed = deque([(0, 0)] * round(FIT_DELAY / (0.05 / SUBSTEPS)))
        self.loss_at = math.inf
        self.commands, self.rows, self.events = [], [], []
        self.options = dict(center_xz_m=(0., 0.), radius_m=.6, height_y_m=.85, direction=1,
                            object_radius_m=.15, clearance_m=.22, x_bounds_m=(-1.25, 1.25),
                            z_bounds_m=(-1.25, 1.25), y_bounds_m=(.4, 1.55),
                            speed_m_s=.03, yaw_rate_deg_s=3., nose_axis='+X',
                            controller=dict(kp=1.5, kd=1., rc_limit=20))
        self.result = dict(flight_settings=self.options, takeoff_requested_at=0., flight_budget_s=300.,
                           min_battery=50, horizontal_response=orbit.MEASURED_RESPONSE,
                           reference_completed=False)
        self.ground = _read_pose(self.latest_status, self.now)
        self.history = OrbitTakeoffHistory(self.ground, started_at=0., nose_axis='+X',
                                           validate_ascent=lambda _: None,
                                           validate_airborne=lambda p: orbit.check_volume(self.options, p))
        # Blocking takeoff: climb by 2 s, then unsteered drift until the late ACK at 5 s.
        for i in range(1, 501):
            self.now = i / 100
            self.xyz[1] = .05 + .75 * min(self.now / 2, 1.)
            if self.now > 2:
                self.xyz[0] += self.drift[0] / 100
                self.xyz[2] += self.drift[1] / 100
                self.velocity = [self.drift[0], 0., self.drift[1]]
            self.history.observe(self.latest_status, self.now)
        monkeypatch.setattr(orbit, 'monotonic', lambda: self.now)
        monkeypatch.setattr(orbit, 'check_operator', lambda _: None)

    @property
    def latest_status(self):
        self.frame = round(self.now * 100) + 1  # one new frame per pose timestamp
        angle = math.radians(self.yaw) / 2
        valid = self.now < self.loss_at
        m = OptiTrackMeasurement(15, self.frame, *self.xyz, 0., math.sin(angle), 0., math.cos(angle),
                                 valid, valid, self.now, self.now, 1)
        return OptiTrackSnapshot(OptiTrackSampleState.VALID if valid else OptiTrackSampleState.TRACKING_INVALID,
                                 m, 0., self.frame)

    def telemetry_status(self):
        return SimpleNamespace(fresh=True, battery_percent=95, age_upper_bound_seconds=0.)

    def event(self, *event):
        self.events.append(event)

    def log(self, *row):
        self.rows.append(row)

    def dispatched(self, *args):
        pass

    def sdk_state(self, status):
        pass

    def advance(self, command):
        dt = 0.05 / SUBSTEPS
        lag = math.exp(-dt / FIT_TAU)
        for _ in range(SUBSTEPS):
            self.delayed.append((command.lr, command.fb))
            lr, fb = (0 if abs(c) <= self.deadband else c for c in self.delayed.popleft())
            heading = math.radians(self.yaw)
            forward, right = FIT_GAIN * fb, self.lr_gain * lr
            target = (math.cos(heading) * forward + math.sin(heading) * right + self.drift[0],
                      command.ud / 170,
                      -math.sin(heading) * forward + math.cos(heading) * right + self.drift[1])
            for axis, goal in enumerate(target):
                old = self.velocity[axis]
                self.velocity[axis] = goal + (old - goal) * lag
                self.xyz[axis] += goal * dt + (old - goal) * FIT_TAU * (1 - lag)
            self.yaw_rate += (-0.38 * command.yaw - self.yaw_rate) * dt / 0.3
            self.yaw += self.yaw_rate * dt
        self.now += 0.05

    def rc_feedback(self, sample, *, on_dispatch_timed, flight_deadline, max_lateness_s):
        assert flight_deadline == self.result['flight_budget_s']
        assert max_lateness_s == orbit.RC_MAX_LATENESS_S
        for _ in range(6000):
            command = sample()
            if command is None:
                return
            self.commands.append(command)
            on_dispatch_timed(command, 'completed', self.now, self.now)
            self.advance(command)
        pytest.fail('Feedback did not terminate')

    def run(self):
        orbit._control(self, self, self, self.result, self.ground, self.history)

    def radii(self):
        return [math.hypot(r[7], r[9]) for r in self.rows if r[7] is not None]


@pytest.mark.parametrize("plant", ["fb_fit_both_axes", "lr_deadband_4", "lr_twice_fb"])
def test_handoff_settles_and_completes_one_orbit(monkeypatch, plant):
    # With a dead band the tangential share of the takeoff drift would reach the volume edge
    # before LR acts; there the radial drift loads LR only once the orbit has turned 90 deg.
    options = {"lr_deadband_4": dict(deadband=4, drift_dir=outward(0)),
               "lr_twice_fb": dict(lr_gain=2 * FIT_GAIN)}.get(plant, {})
    flight = FakeFlight(monkeypatch, **options)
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


def test_drift_beyond_lr_authority_lands_before_the_orbit(monkeypatch):
    # LR at 0.2 of the FB fit gives 5 cm/s at the RC cap, below the 6 cm/s tangential drift.
    flight = FakeFlight(monkeypatch, lr_gain=.2 * FIT_GAIN, drift_dir=outward(45))
    with pytest.raises(RuntimeError, match='launch_not_stabilized|projected_touchdown|tracking'):
        flight.run()
    assert not flight.result['reference_completed']
    assert 'orbit' not in {row[3] for row in flight.rows}
    assert min(flight.radii()) > .15 + .22


def test_drift_beyond_lr_authority_during_the_orbit_waits_then_lands(monkeypatch):
    # FB holds the radial takeoff drift; once the orbit turns it tangential, LR at the cap is too weak.
    # LR at 0.3 of the FB fit gives 7.8 cm/s at the RC cap, below the 8.5 cm/s drift.
    flight = FakeFlight(monkeypatch, lr_gain=.3 * FIT_GAIN, drift_dir=outward(0))
    with pytest.raises(RuntimeError, match='tracking_stalled|tracking_error'):
        flight.run()
    assert 'wait' in {row[-1] for row in flight.rows} and 'orbit' in {row[3] for row in flight.rows}
    assert not flight.result['reference_completed']
    assert min(flight.radii()) > .15 + .22


def test_accepted_takeoff_drift_skips_predicted_touchdown(monkeypatch):
    # Close to the edge the disc rule lands at handoff; the explicit option flies the orbit.
    flight = FakeFlight(monkeypatch, launch_r=1.)
    with pytest.raises(RuntimeError, match='projected_touchdown'):
        flight.run()
    flight = FakeFlight(monkeypatch, launch_r=1.)
    flight.result['accept_takeoff_drift'] = True
    flight.run()
    assert flight.result['reference_completed'] and abs(flight.result['measured_sweep_deg']) >= 360


def test_drift_towards_the_object_lands_at_handoff(monkeypatch):
    flight = FakeFlight(monkeypatch, drift_dir=outward(180))
    with pytest.raises(RuntimeError, match='projected_touchdown'):
        flight.run()
    assert not flight.commands


def test_tracking_loss_during_startup_aborts_before_next_command(monkeypatch):
    flight = FakeFlight(monkeypatch)
    flight.loss_at = 5.48
    with pytest.raises(RuntimeError, match='Tracking lost during launch stabilization'):
        flight.run()
    assert len(flight.commands) == 10
    assert not flight.result['reference_completed']


def test_no_time_for_one_orbit_prevents_rc(monkeypatch):
    flight = FakeFlight(monkeypatch)
    flight.result['flight_budget_s'] = 100.
    with pytest.raises(TimeoutError, match='Insufficient time'):
        flight.run()
    assert not flight.commands

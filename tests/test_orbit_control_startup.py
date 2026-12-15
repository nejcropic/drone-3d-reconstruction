"""Exercise the shared physical-orbit feedback callback with scripted poses only."""
import math
from types import SimpleNamespace

import pytest

from drone_capture._optitrack_hold import _read_pose
from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot, RC
from scripts import physical_orbit as orbit
from scripts.orbit_launch import OrbitTakeoffHistory


class FakeFlight:
    def __init__(self, monkeypatch):
        self.now = 0.
        self.xyz = (.66, .05, 0.)
        self.yaw = 180.
        self.valid = True
        self.loss_at = math.inf
        self.commands, self.rows, self.events = [], [], []
        self.options = dict(center_xz_m=(0., 0.), radius_m=.6, height_y_m=.85,
                            object_radius_m=.15, clearance_m=.22, x_bounds_m=(-1.25, 1.25),
                            z_bounds_m=(-1.25, 1.25), y_bounds_m=(.4, 1.55),
                            speed_m_s=.03, yaw_rate_deg_s=3., nose_axis='+X')
        self.result = dict(flight_settings=self.options, takeoff_requested_at=0., flight_budget_s=200.,
                           min_battery=50, horizontal_response=((0., .005), (.005, 0.)),
                           reference_completed=False)
        self.ground = _read_pose(self.latest_status, self.now)
        self.history = OrbitTakeoffHistory(self.ground, started_at=0., nose_axis='+X',
                                           validate_ascent=lambda _: None,
                                           validate_airborne=lambda p: orbit.check_volume(self.options, p))
        for i in range(1, 101):
            self.now = i / 100
            self.xyz = (.66 + .1*self.now, .05 + .8*min(self.now/.7, 1.), 0.)
            self.history.observe(self.latest_status, self.now)
        monkeypatch.setattr(orbit, 'monotonic', lambda: self.now)
        monkeypatch.setattr(orbit, 'check_operator', lambda _: None)

    @property
    def latest_status(self):
        angle = math.radians(self.yaw)/2
        valid = self.valid and self.now < self.loss_at
        frame = round(self.now*100) + 1
        m = OptiTrackMeasurement(15, frame, *self.xyz, 0., math.sin(angle), 0., math.cos(angle),
                                valid, valid, self.now, self.now, 1)
        return OptiTrackSnapshot(OptiTrackSampleState.VALID if valid else OptiTrackSampleState.TRACKING_INVALID,
                                m, 0., frame)

    def telemetry_status(self):
        return SimpleNamespace(fresh=True, battery_percent=95, age_upper_bound_seconds=0.)

    def event(self, *event):
        self.events.append(event)

    def log(self, *row):
        self.rows.append(row)

    def dispatched(self, *args):
        pass

    def rc_feedback(self, sample, *, on_dispatch_timed, flight_deadline):
        assert flight_deadline == self.result['flight_budget_s']
        for i in range(4000):
            self.now = 1. + i/20
            # Scripted recovery, then ideal tracking of the previous reference.
            # This tests orchestration and control math, not flight dynamics.
            if i == 0:
                pass  # The first feedback tick observes the exact ACK frame.
            elif self.now <= 5.:
                self.xyz = (.76 - .025*(self.now-1.), .85, 0.)
            elif self.rows:
                self.xyz = tuple(self.rows[-1][11:14])
                self.yaw = self.rows[-1][14]
            command = sample()
            if command is None:
                return
            self.commands.append(command)
            on_dispatch_timed(command, 'completed', self.now, self.now)
        pytest.fail('Feedback did not terminate')

    def run(self):
        orbit._control(self, self, self, self.result, self.ground, takeoff_history=self.history)


def test_stabilization_to_complete_circle(monkeypatch):
    flight = FakeFlight(monkeypatch)
    flight.run()
    assert flight.commands[0] == RC(fb=3)
    assert all(max(abs(c.lr), abs(c.fb)) <= 4 and c.ud == c.yaw == 0 for c in flight.commands[:80])
    assert all(max(map(abs, c.channels)) <= 10 for c in flight.commands)
    assert {'stabilize', 'approach', 'orbit'} == {row[3] for row in flight.rows}
    assert ('launch_stabilization_started',) in flight.events
    assert ('launch_stabilization_finished',) in flight.events
    assert flight.result['reference_completed']
    assert flight.result['launch_handoff']['velocity_xyz_m_s'] == pytest.approx((.1, 0., 0.))
    assert flight.result['launch_handoff']['reference']['position'] == pytest.approx((.66, .85, 0.))


def test_tracking_loss_during_startup_aborts_before_next_command(monkeypatch):
    flight = FakeFlight(monkeypatch)
    flight.loss_at = 1.5
    with pytest.raises(RuntimeError, match='Tracking lost during launch stabilization'):
        flight.run()
    assert len(flight.commands) == 10
    assert not flight.result['reference_completed']


def test_no_time_for_startup_prevents_rc(monkeypatch):
    flight = FakeFlight(monkeypatch)
    flight.result['flight_budget_s'] = 7.
    with pytest.raises(TimeoutError, match='Insufficient time'):
        flight.run()
    assert not flight.commands

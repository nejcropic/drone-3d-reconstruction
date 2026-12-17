"""Run the actual shared callback against deterministic fake I/O; no sockets."""
from types import SimpleNamespace

import pytest

from drone_capture.flight.launch_handoff import LaunchHandoff
from scripts.flight.horizontal_hold import HoldSettings, PoseGuard, run_hold_control
from drone_capture.flight.horizontal_hold_math import Velocity, projected_touchdown_offset


def pose(xyz, stamp, frame, yaw=0.):
    return SimpleNamespace(position=xyz, received=stamp, frame=frame, yaw=yaw, body=15, stream=1)


def snapshot(p):
    return SimpleNamespace(state="valid", measurement=SimpleNamespace(
        position_m=p.position, received_monotonic_seconds=p.received, frame_number=p.frame,
        rigid_body_id=p.body, session_generation=p.stream, tracking_valid=True,
        reported_tracking_valid=True))


class FakeFlight:
    def __init__(self):
        self.ground = pose((1., .9, 2.), 0., 1)
        # 0.15 m offset at 0.08 m/s from 0.75 m: projected touchdown stays inside 0.5 m.
        self.anchor = pose((1.15, 1.65, 2.), 1., 122)
        self.now = 1.
        self.position = self.anchor.position
        self.speed = .08
        self.commands = []
        self.dispatches = []
        self.fresh = True
        self.guard = PoseGuard(self.ground, lambda a, b: True)
        self.guard.accept(pose(self.ground.position, .01, 2), False)
        self.guard.accept(self.anchor, True)
        self.summary = {"samples": []}
        self.settings = HoldSettings(baseline_s=0)

    def launch(self):
        h = LaunchHandoff(self.ground, height_m=.8, settings=self.settings)
        for i in range(31):
            t = .75 + i / 120
            h.observe(snapshot(pose((self.anchor.position[0] + self.speed * (t - 1), 1.65, 2.), t, 92+i)))
        return h.prepare(self.anchor, self.now)

    def read_pose(self, airborne):
        return self.guard.accept(pose(self.position, self.now, 122+len(self.commands)), airborne)

    def telemetry(self):
        return SimpleNamespace(fresh=self.fresh)

    def rc_feedback(self, sample, *, on_dispatch_timed, flight_deadline):
        assert flight_deadline == pytest.approx(5.3)
        for i in range(81):
            self.now = 1. + i * .05
            rc = sample()
            if rc is None:
                assert i == 80
                return
            self.commands.append(rc)
            on_dispatch_timed(rc, "completed", self.now, self.now)
            # Hypothetical yaw-zero first-order forward response. No LAND model.
            self.speed += .05 * (.0129447 * rc.fb - self.speed) / 1.2966
            self.position = (self.position[0] + .05*self.speed, *self.position[1:])
        pytest.fail("Feedback did not terminate")

    def run(self, launch=None):
        recorder = SimpleNamespace(on_dispatch=lambda *args: self.dispatches.append(args))
        run_hold_control(self, recorder, self.read_pose, self.telemetry, lambda: self.now,
                         self.anchor, self.settings, False, self.summary, launch=launch)


def test_active_candidate_uses_same_feedback_path_as_default():
    baseline = FakeFlight()
    baseline.run()
    candidate = FakeFlight()
    candidate.run(candidate.launch())
    assert baseline.commands[0].channels == (0, 0, 0, 0)
    assert candidate.commands[0].channels == (0, -4, 0, 0)
    assert candidate.summary["reference_xyz_m"] == (1., 1.65, 2.)
    assert candidate.summary["samples"][0]["velocity_xz"] == pytest.approx((.08, 0.))
    assert len(candidate.commands) == len(candidate.dispatches) == 80
    assert all(max(abs(c.lr), abs(c.fb)) <= 4 and c.ud == c.yaw == 0 for c in candidate.commands)
    assert candidate.position[0] < baseline.position[0]


def test_missing_seed_does_not_dispatch():
    f = FakeFlight()
    state, _ = f.launch()
    with pytest.raises(RuntimeError, match="initialized"):
        f.run((state, Velocity()))
    assert not f.commands


def test_stale_telemetry_does_not_dispatch():
    f = FakeFlight()
    f.fresh = False
    with pytest.raises(RuntimeError, match="telemetry stale"):
        f.run(f.launch())
    assert not f.commands


def test_boundary_still_aborts_before_dispatch():
    f = FakeFlight()
    launch = f.launch()
    f.position = (1.51, 1.65, 2.)
    with pytest.raises(RuntimeError, match="Horizontal laboratory boundary"):
        f.run(launch)
    assert not f.commands


def test_altitude_drift_remains_independent_of_requested_height():
    f = FakeFlight()
    launch = f.launch()
    f.position = (1.25, 1.9, 2.)
    with pytest.raises(RuntimeError, match="Altitude drift"):
        f.run(launch)
    assert not f.commands


def test_return_cannot_begin_with_neutral_wait():
    f = FakeFlight()
    launch = f.launch()
    f.settings = HoldSettings()
    with pytest.raises(ValueError, match="immediate feedback"):
        f.run(launch)
    assert not f.commands


def test_outward_motion_consuming_remaining_radius_stops_before_crossing():
    f = FakeFlight()
    f.anchor.position = f.position = (1.46, 1.65, 2.)
    launch = f.launch()
    with pytest.raises(RuntimeError, match="Projected drift"):
        f.run(launch)
    # 0.46 m offset, LAND travel from 0.75 m at 0.08 m/s and the descent drift margin.
    assert f.summary["projected_offset_m"] == pytest.approx(projected_touchdown_offset((.46, 0.), (.08, 0.), .75))
    assert f.summary["projected_offset_m"] > .46 + 2.5 * .08
    assert not f.commands


def test_feedback_uses_updated_yaw_not_launch_yaw():
    f = FakeFlight()
    f.anchor.yaw = 10
    f.run(f.launch())
    assert f.commands[0].channels == (0, -4, 0, 0)

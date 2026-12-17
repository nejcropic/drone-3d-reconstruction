"""Reproducible offline OptiTrack replay and paired trajectory experiments."""

import csv
from collections import deque
from dataclasses import dataclass
import math
from pathlib import Path
import random
from statistics import fmean

from drone_capture.flight.optitrack_hold import _PoseHold, _read_pose
from drone_capture.config import load_trajectory_config
from drone_capture.models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot, RC
from drone_capture.trajectory import CaptureWaypoint, MotionReference, TimedTrajectory, _angle_delta, plan_capture_trajectory
from examples.drone.optitrack_step import within_step_limits
from examples.drone.simulate_trajectory_segment import pose

ROOT = Path(__file__).resolve().parents[2]
LAB = ROOT / "data/lab"


def _rmse(errors):
    return math.sqrt(fmean(e * e for e in errors))


def _recorded_snapshot(row):
    def number(key):
        return float(row[key]) if row[key] else None

    measurement = OptiTrackMeasurement(
        int(row["rigid_body_id"]), int(row["frame_number"]),
        number("x_m"), number("y_m"), number("z_m"),
        number("qx"), number("qy"), number("qz"), number("qw"),
        row["tracking_valid"] == "1", row["reported_tracking_valid"] == "1",
        number("source_timestamp_seconds"),
        float(row["received_monotonic_seconds"]), int(row["session_generation"]),
    )
    return OptiTrackSnapshot(OptiTrackSampleState(row["sample_state"]), measurement,
                             number("age_seconds"), measurement.frame_number)


def replay(path):
    """Replay recorded inputs only. Never infer a new flight from old positions."""
    hold = None
    errors = []
    commands = []
    with path.open(encoding="utf-8-sig", newline="") as stream:
        for row in csv.DictReader(stream):
            # One sampled pose per tick, without dispatch copies or phase markers.
            if row["phase"] != "outbound" or row.get("rc_dispatch"):
                continue
            now = float(row["control_monotonic_seconds"])
            snapshot = _recorded_snapshot(row)
            target = float(row["x_ref"]), float(row["y_ref"]), float(row["z_ref"])
            current = _read_pose(snapshot, now)
            if current is None:
                raise TimeoutError("Invalid recorded pose")
            if hold is None:
                hold = _PoseHold(snapshot, target_position=target, rc_limit=10)
                start = previous = current
            errors.append(math.dist(current.position, target))
            if not within_step_limits(current, previous, start, start):
                break
            previous = current
            hold.set_target_position(target)
            commands.append(hold.step(snapshot, now=now))
    if not errors:
        raise ValueError("Missing outbound samples")
    return _rmse(errors), min(errors), commands


def replay_loss(path):
    """Sample the recorded manual motion at 20 Hz until a real tracking gap trips the guard."""
    with path.open(encoding="utf-8-sig", newline="") as stream:
        rows = csv.DictReader(stream)
        latest = _recorded_snapshot(next(rows))
        hold = _PoseHold(latest)
        start = latest.measurement.received_monotonic_seconds
        tick = 0
        lost = None
        for row in rows:
            snapshot = _recorded_snapshot(row)
            while (now := start + tick / 20) < snapshot.measurement.received_monotonic_seconds:
                if _read_pose(latest, now) is None and lost is None:
                    lost = now
                try:
                    command = hold.step(latest, now=now)
                except TimeoutError:
                    if lost is None:
                        raise
                    return now - lost
                if lost is not None and command != RC():
                    lost = None
                tick += 1
            latest = snapshot
    return None


@dataclass(frozen=True)
class Result:
    rmse_mm: float
    yaw_rmse_deg: float
    peak_mm: float
    tail_peak_mm: float
    overshoot_mm: float
    completed: bool


class FlightDynamics:
    """20 Hz delayed RC response shared by offline simulations."""

    def __init__(self, first, *, horizontal_gain=1.0, yaw_gain=1.0, delay_ticks=2):
        self.position, self.yaw = first.position, first.yaw_deg
        self.velocity = (0.0,) * 4
        self.delayed = deque([RC()] * delay_ticks)
        self.horizontal_gain = horizontal_gain
        self.yaw_gain = yaw_gain

    def advance(self, command, now):
        self.delayed.append(command)
        lr, fb, ud, turn = self.delayed.popleft().channels
        lr *= self.horizontal_gain
        fb *= self.horizontal_gain
        turn *= self.yaw_gain
        # Do not reuse the inverse controller calibration as ground truth.
        heading = math.radians(self.yaw + 6)
        forward, right = 0.00155 * fb - 0.00060 * lr, 0.00025 * fb + 0.00205 * lr
        gust = 0.018 if 0.8 <= now < 1.3 else 0.0
        demand = (math.cos(heading) * forward + math.sin(heading) * right,
                  ud / (180 if ud >= 0 else 210),
                  -math.sin(heading) * forward + math.cos(heading) * right + gust, -0.35 * turn)
        self.velocity = tuple(old + (new - old) * (1 - math.exp(-0.05 / 0.25))
                              for old, new in zip(self.velocity, demand))
        self.position = tuple(p + v / 20 for p, v in zip(self.position, self.velocity[:3]))
        self.yaw += self.velocity[3] / 20


def simulate(path, *, feedforward, seed=0, dropout=1, limit=20,
             horizontal_gain=1.0, yaw_gain=1.0, delay_ticks=2, observer=None, progress=None):
    """20 Hz with delayed noisy measurements, command lag and a mismatched plant."""
    rng = random.Random(seed)
    first = path.at(0)
    position, yaw = first.position, first.yaw_deg
    plant = FlightDynamics(first, horizontal_gain=horizontal_gain, yaw_gain=yaw_gain, delay_ticks=delay_ticks)
    hold = _PoseHold(pose(0, position, math.radians(yaw)), rc_limit=limit)
    errors, angles = [], []
    overshoot = 0.0
    end = path.at(path.duration)
    # Positive projection beyond the terminal plane of the final straight leg.
    final_v = path.at(math.nextafter(path.duration, 0)).velocity
    speed = math.hypot(*final_v)
    observed = pose(0, position, math.radians(yaw))
    previous_command = RC()
    duration_limit = path.duration if progress is None else 5 * path.duration
    for tick in range(math.ceil((duration_limit + 4) * 20) + 1):
        now = tick / 20
        if progress is not None and progress.finished_at is None and now > duration_limit:
            raise TimeoutError("Adaptive simulation exceeded duration limit.")
        sample = observed
        if 35 <= tick < 35 + dropout:
            sample = OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, tick)
        target = (path.at(now) if progress is None else
                  progress.reference(path, now, sample, previous_command, limit))
        finish_time = path.duration if progress is None else progress.finished_at
        errors.append(math.dist(position, target.position))
        angles.append(abs(_angle_delta(yaw, target.yaw_deg)))
        if finish_time is not None and now >= finish_time and speed:
            overshoot = max(overshoot, sum((p - q) * v for p, q, v in zip(position, end.position, final_v)) / speed)
        if not feedforward:
            target = MotionReference(target.position, target.yaw_deg)
        command = hold.step(sample, now=now, reference=target)
        if observer is not None:
            observer(now, target, sample, command)
        previous_command = command
        if progress is not None and finish_time is not None and now >= finish_time + 4:
            break
        # The next observation is one frame old when consumed.
        noisy = tuple(p + rng.gauss(0, 0.0015) for p in position)
        if tick:
            observed = pose(tick, noisy, math.radians(yaw + rng.gauss(0, 0.18)))
        plant.advance(command, now)
        position, yaw = plant.position, plant.yaw
    tail = max(errors[-21:])
    return Result(1000 * _rmse(errors), _rmse(angles), 1000 * max(errors), 1000 * tail,
                  1000 * overshoot, tail <= 0.02 and max(angles[-21:]) <= 3)


def main():
    line = [CaptureWaypoint(x, 1, 0, 1, 0, False) for x in (0, 0.10)]
    plans = {"line": line, "config": list(plan_capture_trajectory(**load_trajectory_config(ROOT / "config.yaml")))}
    if (LAB / "measurements.csv").is_file():
        timeout = replay_loss(LAB / "measurements.csv")
        print("Manual tracking replay:", "no timeout" if timeout is None else f"timeout after {timeout:.3f} s")
    for path in (LAB / "flight.csv", LAB / "flight_2.csv", LAB / "flight_new/flight.csv"):
        if not path.is_file():
            continue
        rms, best, commands = replay(path)
        print(f"{path.relative_to(LAB)}: measured outbound RMS {1000*rms:.2f} mm, "
              f"min {1000*best:.2f} mm, replay {len(commands)} RC, "
              f"{sum(10 in map(abs, c.channels) for c in commands)} at limit")
    if (LAB / "trajectory.csv").is_file():
        with (LAB / "trajectory.csv").open(encoding="utf-8-sig", newline="") as stream:
            points = [CaptureWaypoint(*(float(row[k]) for k in ("x_m", "y_m", "z_m", "look_x", "look_z")),
                                      row["capture"] == "1") for row in csv.DictReader(stream)]
        plans["lab circle"] = points
    for name, points in plans.items():
        path = TimedTrajectory(points, speed_m_s=0.024, yaw_rate_deg_s=5, ramp_seconds=1)
        for ff in (False, True):
            runs = [simulate(path, feedforward=ff, seed=seed) for seed in range(5)]
            print(f"{name}, feedforward={ff}, duration={path.duration:.2f}s: "
                  f"RMSE {fmean(r.rmse_mm for r in runs):.2f} mm, yaw {fmean(r.yaw_rmse_deg for r in runs):.2f} deg, "
                  f"peak {max(r.peak_mm for r in runs):.2f} mm, tail {max(r.tail_peak_mm for r in runs):.2f} mm, "
                  f"overshoot {max(r.overshoot_mm for r in runs):.2f} mm, completed {sum(r.completed for r in runs)}/5")


if __name__ == "__main__":
    main()

"""Fly the real physical_orbit control callback against a model of this Tello, offline.

Nominal response is the only identified one (FB+10 of 15 Dec 2026). LR, drift changes,
noise and losses are assumptions that a sweep varies. Results are simulation, never
evidence about the aircraft.
"""

import argparse
import csv
from collections import deque
from concurrent.futures import ProcessPoolExecutor
from dataclasses import asdict, dataclass, replace
import itertools
import json
import math
from pathlib import Path
import random
from statistics import fmean, median
from types import SimpleNamespace
from unittest.mock import patch

from drone_capture.flight import orbit_launch
from drone_capture.flight.horizontal_hold_math import FIT_DELAY, FIT_GAIN, FIT_TAU
from drone_capture.flight.optitrack_hold import _PoseHold, _read_pose
from drone_capture.models import RC, OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
from drone_capture.trajectory import MotionReference
from scripts.flight import physical_orbit as orbit

SUBSTEPS = 10


@dataclass(frozen=True)
class Plant:
    """Body velocity response, disturbance and sensing. Units: m, s, deg, RC."""

    fb_gain: float = FIT_GAIN        # measured, one pulse
    lr_gain: float = FIT_GAIN        # assumed equal; not identified on this aircraft
    tau: float = FIT_TAU
    delay: float = FIT_DELAY
    yaw_gain: float = -0.38          # deg/s per RC in the controller; Jan's flight fits -0.66
    deadband: int = 0
    drift: float = 0.085             # 17 Dec takeoff hover
    drift_direction: float = 30.0    # deg from radially outward at launch
    drift_turn: float = 0.0          # deg/s, slowly rotating disturbance
    gust: float = 0.0                # standard deviation of a 5 s random disturbance [m/s]
    pose_noise: float = 0.0          # m
    yaw_noise: float = 0.0           # deg
    dropout_every: float = 0.0       # s between tracking losses
    dropout: float = 0.1             # s
    rc_loss: float = 0.0             # probability that one RC packet is lost
    battery_per_minute: float = 0.0


NOMINAL = Plant(yaw_gain=-0.66, gust=0.01, pose_noise=0.0005, yaw_noise=0.1, battery_per_minute=8.0)
SCENARIOS = {
    "ideal": Plant(),
    "nominal": NOMINAL,
    "weak LR (0.6x)": replace(NOMINAL, lr_gain=0.6 * FIT_GAIN),
    "strong LR (1.5x)": replace(NOMINAL, lr_gain=1.5 * FIT_GAIN),
    "dead band 4 RC": replace(NOMINAL, deadband=4),
    "slow (delay 0.5 s)": replace(NOMINAL, delay=0.5),
    "fast (tau 0.7 s)": replace(NOMINAL, tau=0.7),
    "drift turning 3 deg/s": replace(NOMINAL, drift_turn=3.0),
    "gusts 4 cm/s": replace(NOMINAL, gust=0.04),
    "pose loss 0.04 s every 10 s": replace(NOMINAL, dropout_every=10.0, dropout=0.04),
    "pose loss 0.10 s every 10 s": replace(NOMINAL, dropout_every=10.0),
    "10 % RC loss": replace(NOMINAL, rc_loss=0.1),
    "drift above LR authority": replace(NOMINAL, drift=0.18, lr_gain=0.6 * FIT_GAIN),
    "battery 20 %/min": replace(NOMINAL, battery_per_minute=20.0),
}


class NoFeedforward(_PoseHold):
    def step(self, snapshot, *, now, reference=None):
        if reference is not None:
            reference = MotionReference(reference.position, reference.yaw_deg)
        return super().step(snapshot, now=now, reference=reference)


class ScheduledGain(_PoseHold):
    """Half the proportional gain below 3 cm, full gain above 8 cm of horizontal error."""

    def _command(self, pose):
        full = self._kp
        error = math.dist((pose.position[0], pose.position[2]), (self._target.position[0], self._target.position[2]))
        self._kp = full * (0.5 + 0.5 * max(0.0, min(1.0, (error - 0.03) / 0.05)))
        try:
            return super()._command(pose)
        finally:
            self._kp = full


CONTROLLERS = {  # (hold class, integral gain)
    "PD": (NoFeedforward, 0.0),
    "FF+PD": (_PoseHold, 0.0),
    "FF+PD+I (flight code)": (_PoseHold, orbit.INTEGRAL_GAIN),
    "FF+scheduled PD+I": (ScheduledGain, orbit.INTEGRAL_GAIN),
}
OPTIONS = dict(center_xz_m=(0., 0.), radius_m=.6, height_y_m=.85, direction=1, object_radius_m=.15, clearance_m=.22,
               x_bounds_m=(-1.25, 1.25), z_bounds_m=(-1.25, 1.25), y_bounds_m=(.4, 1.55), speed_m_s=.02,
               yaw_rate_deg_s=3., nose_axis='+X', controller=dict(kp=1.5, kd=1., rc_limit=20))


class SimulatedFlight:
    """Clock, tracker, SDK driver and recorder of one flight. 20 Hz RC loop, 100 Hz poses."""

    relative_sharpness = None

    def __init__(self, plant=Plant(), *, options=None, launch_radius=.8, budget=300., strategy="baseline", seed=0):
        self.plant = plant
        self.rng = random.Random(seed)
        angle = math.radians(45 + plant.drift_direction)
        self.steady = plant.drift * math.cos(angle), plant.drift * math.sin(angle)
        self.gust = [0., 0.]
        self.now = 0.
        self.frame = 1
        # Launch outside the ring on the volume diagonal, nose towards the object.
        c = launch_radius / math.sqrt(2)
        self.xyz = [c, .05, c]
        self.yaw = math.degrees(math.atan2(c, -c))
        self.velocity = [0., 0., 0.]  # world x, y, z
        self.yaw_rate = 0.
        self.delayed = deque([(0, 0)] * round(plant.delay / (0.05 / SUBSTEPS)))
        self.loss_at = math.inf
        self.noise = (0., 0., 0., 0.)
        self.commands, self.rows, self.events = [], [], []
        self.options = OPTIONS | (options or {})
        self.result = dict(flight_settings=self.options, takeoff_requested_at=0., flight_budget_s=budget,
                           min_battery=50, horizontal_response=orbit.MEASURED_RESPONSE,
                           reference_completed=False, strategy=strategy)
        self.ground = _read_pose(self.latest_status, self.now)
        self.history = orbit.OrbitTakeoffHistory(self.ground, started_at=0., nose_axis='+X',
                                                 validate_ascent=lambda _: None,
                                                 validate_airborne=lambda p: orbit.check_volume(self.options, p))
        # Blocking takeoff: climb by 2 s, then unsteered drift until the late ACK at 5 s.
        for i in range(1, 501):
            self.now = i / 100
            self.xyz[1] = .05 + .75 * min(self.now / 2, 1.)
            if self.now > 2:
                self.xyz[0] += self.steady[0] / 100
                self.xyz[2] += self.steady[1] / 100
                self.velocity = [self.steady[0], 0., self.steady[1]]
            self.history.observe(self.latest_status, self.now)

    @property
    def latest_status(self):
        self.frame = round(self.now * 100) + 1  # one new frame per pose timestamp
        dx, dy, dz, dyaw = self.noise
        angle = math.radians(self.yaw + dyaw) / 2
        every = self.plant.dropout_every
        lost = every and self.now > 10 and self.now % every < self.plant.dropout
        valid = self.now < self.loss_at and not lost
        m = OptiTrackMeasurement(15, self.frame, self.xyz[0] + dx, self.xyz[1] + dy, self.xyz[2] + dz,
                                 0., math.sin(angle), 0., math.cos(angle), valid, valid, self.now, self.now, 1)
        return OptiTrackSnapshot(OptiTrackSampleState.VALID if valid else OptiTrackSampleState.TRACKING_INVALID,
                                 m, 0., self.frame)

    def telemetry_status(self):
        battery = 95 - self.plant.battery_per_minute * self.now / 60
        return SimpleNamespace(fresh=True, battery_percent=math.floor(battery), age_upper_bound_seconds=0.)

    def event(self, *event):
        self.events.append(event)

    def log(self, *row):
        self.rows.append(row)

    def dispatched(self, *args):
        pass

    def sdk_state(self, status):
        pass

    def advance(self, command):
        plant, dt = self.plant, 0.05 / SUBSTEPS
        turn = math.radians(plant.drift_turn * self.now)
        x, z = self.steady
        drift = (x * math.cos(turn) - z * math.sin(turn), x * math.sin(turn) + z * math.cos(turn))
        if plant.gust:
            decay = math.exp(-0.05 / 5)
            self.gust = [g * decay + self.rng.gauss(0, plant.gust * math.sqrt(1 - decay * decay)) for g in self.gust]
        drift = [d + g for d, g in zip(drift, self.gust)]
        lag = math.exp(-dt / plant.tau)
        for _ in range(SUBSTEPS):
            self.delayed.append((command.lr, command.fb))
            lr, fb = (0 if abs(c) <= plant.deadband else c for c in self.delayed.popleft())
            heading = math.radians(self.yaw)
            forward, right = plant.fb_gain * fb, plant.lr_gain * lr
            target = (math.cos(heading) * forward + math.sin(heading) * right + drift[0],
                      command.ud / 170,
                      -math.sin(heading) * forward + math.cos(heading) * right + drift[1])
            for axis, goal in enumerate(target):
                old = self.velocity[axis]
                self.velocity[axis] = goal + (old - goal) * lag
                self.xyz[axis] += goal * dt + (old - goal) * plant.tau * (1 - lag)
            self.yaw_rate += (plant.yaw_gain * command.yaw - self.yaw_rate) * dt / 0.3
            self.yaw += self.yaw_rate * dt
        self.now += 0.05
        if plant.pose_noise or plant.yaw_noise:
            self.noise = (*(self.rng.gauss(0, plant.pose_noise) for _ in range(3)), self.rng.gauss(0, plant.yaw_noise))

    def rc_feedback(self, sample, *, on_dispatch_timed, flight_deadline, max_lateness_s):
        if flight_deadline != self.result['flight_budget_s'] or max_lateness_s != orbit.RC_MAX_LATENESS_S:
            raise AssertionError("Unexpected feedback limits")
        applied = RC()
        for _ in range(20 * 600):
            command = sample()
            if command is None:
                return
            self.commands.append(command)
            on_dispatch_timed(command, 'completed', self.now, self.now)
            if not self.plant.rc_loss or self.rng.random() >= self.plant.rc_loss:
                applied = command  # A lost packet prolongs the previous command.
            self.advance(applied)
        raise AssertionError('Feedback did not terminate')

    def run(self):
        with patch.object(orbit, 'monotonic', lambda: self.now), patch.object(orbit, 'check_operator', lambda _: None):
            orbit._control(self, self, self, self.result, self.ground, self.history)

    def radii(self):
        return [math.hypot(r[7], r[9]) for r in self.rows if r[7] is not None]


@dataclass(frozen=True)
class Case:
    scenario: str = "nominal"
    controller: str = "FF+PD+I (flight code)"
    strategy: str = "baseline"
    kp: float = 1.5
    kd: float = 1.0
    rc_limit: int = 20
    speed: float = 0.02
    seed: int = 0
    launch_radius: float = 0.8
    drift: float | None = None
    drift_direction: float | None = None
    accept_takeoff_drift: bool = False


def trial(case):
    """One complete flight. A flight that lands early is a result, not an error of the study."""
    hold, integral = CONTROLLERS[case.controller]
    changes = {k: v for k in ("drift", "drift_direction") if (v := getattr(case, k)) is not None}
    flight = SimulatedFlight(replace(SCENARIOS[case.scenario], **changes), strategy=case.strategy, seed=case.seed,
                             launch_radius=case.launch_radius, options={
        # The heading must keep up with the ring, else yaw_rate_deg_s silently caps the speed.
        "speed_m_s": case.speed, "yaw_rate_deg_s": max(3.0, 1.2 * math.degrees(case.speed / OPTIONS["radius_m"])),
        "controller": dict(kp=case.kp, kd=case.kd, rc_limit=case.rc_limit)})
    flight.result["accept_takeoff_drift"] = case.accept_takeoff_drift
    with patch.object(orbit_launch, "_PoseHold", hold), patch.object(orbit, "INTEGRAL_GAIN", integral):
        try:
            flight.run()
            reason = flight.result.get("termination", "completed")
        except (RuntimeError, TimeoutError) as error:
            reason = str(error)
    rows = [r for r in flight.rows if r[3] == "orbit" and r[5]]
    channels = [c.channels for c in flight.commands]
    settled = next((e for e in flight.events if e == ("launch_stabilization_finished",)), None)
    waiting = sum(r[-1] == "wait" for r in rows)
    return asdict(case) | {
        "completed": flight.result["reference_completed"], "termination": reason, "settled": settled is not None,
        "position_rmse_m": math.sqrt(fmean(r[15] ** 2 for r in rows)) if rows else None,
        "max_error_m": max((r[15] for r in rows), default=None),
        "yaw_rmse_deg": math.sqrt(fmean(r[16] ** 2 for r in rows)) if rows else None,
        "min_object_distance_m": min(flight.radii(), default=None),
        "saturated_fraction": fmean(max(abs(c[0]), abs(c[1])) >= case.rc_limit for c in channels) if channels else None,
        "waiting_fraction": waiting / len(rows) if rows else None,
        "rc_change_mean": fmean(abs(a - b) for x, y in itertools.pairwise(channels) for a, b in zip(x[:2], y[:2]))
        if len(channels) > 1 else None,
        "orbit_seconds": rows[-1][2] - rows[0][2] if rows else None,
        "sweep_deg": abs(flight.result["measured_sweep_deg"]) if "measured_sweep_deg" in flight.result else 0.0,
    }


def summarize(results, keys):
    """Aggregate the seeds: completion rate, medians and the worst error."""
    def middle(group, name):
        values = [r[name] for r in group if r[name] is not None]
        return median(values) if values else None

    groups = {}
    for result in results:
        groups.setdefault(tuple(result[k] for k in keys), []).append(result)
    return [dict(zip(keys, key)) | {
        "runs": len(group), "completed": sum(r["completed"] for r in group),
        **{name: middle(group, name) for name in ("position_rmse_m", "max_error_m", "yaw_rmse_deg", "saturated_fraction",
                                                  "waiting_fraction", "rc_change_mean", "orbit_seconds")},
        "min_object_distance_m": min((r["min_object_distance_m"] for r in group if r["min_object_distance_m"]), default=None),
        "terminations": sorted({r["termination"].split(":")[0] for r in group if not r["completed"]}),
    } for key, group in groups.items()]


def studies(seeds):
    """Which controller structure, which gains, which speed policy, and where to launch in unsteered drift."""
    runs = range(seeds)
    yield "controllers", ("scenario", "controller"), [
        Case(scenario=s, controller=c, seed=k) for s in SCENARIOS for c in CONTROLLERS for k in runs]
    yield "gains", ("kp", "kd", "scenario"), [
        Case(scenario=s, kp=kp, kd=kd, seed=k) for kp in (0.5, 1.0, 1.5, 2.0, 2.5) for kd in (0.5, 1.0, 1.5)
        for s in ("nominal", "slow (delay 0.5 s)", "drift turning 3 deg/s", "strong LR (1.5x)") for k in runs]
    yield "speed", ("speed", "strategy", "scenario"), [
        Case(scenario=s, strategy=p, speed=v, seed=k) for v in (0.02, 0.03, 0.05) for p in orbit.STRATEGIES
        for s in ("nominal", "gusts 4 cm/s", "weak LR (0.6x)") for k in runs]


    yield "launch", ("accept_takeoff_drift", "launch_radius", "drift"), [
        Case(launch_radius=r, drift=d, drift_direction=a, accept_takeoff_drift=x)
        for x in (False, True) for r in (0.6, 0.7, 0.8, 0.9) for d in (0.05, 0.085, 0.12, 0.16) for a in range(0, 360, 45)]


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path, help="New folder for summary.csv and results.json.")
    parser.add_argument("--study", choices=("controllers", "gains", "speed", "launch"), help="Default: all.")
    parser.add_argument("--seeds", type=int, default=3)
    args = parser.parse_args(argv)
    if args.seeds < 1:
        parser.error("--seeds must be positive.")
    args.output.mkdir(parents=True, exist_ok=False)
    report = {"synthetic": True, "plant_nominal": asdict(NOMINAL)}
    with ProcessPoolExecutor() as pool:
        for name, keys, cases in studies(args.seeds):
            if args.study not in (None, name):
                continue
            results = list(pool.map(trial, cases, chunksize=4))
            table = summarize(results, keys)
            report[name] = {"summary": table, "trials": results}
            with (args.output / f"{name}.csv").open("x", encoding="utf-8", newline="") as stream:
                writer = csv.DictWriter(stream, fieldnames=table[0])
                writer.writeheader()
                writer.writerows(table)
            print(f"\n{name} (simulation)")
            for row in table:
                label = " | ".join(str(row[k]) for k in keys)
                rmse = "-" if row["position_rmse_m"] is None else f"{1000 * row['position_rmse_m']:.0f} mm"
                print(f"{label:60} {row['completed']}/{row['runs']}  RMSE {rmse:>7}  {', '.join(row['terminations'])}")
    (args.output / "results.json").write_text(json.dumps(report, indent=2), encoding="utf-8")


if __name__ == "__main__":
    main()

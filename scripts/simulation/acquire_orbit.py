"""Acquire the complete configured orbit offline. No hardware backend."""

import argparse
import csv
import json
import math
import time
import tracemalloc
from collections import deque
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
from threading import current_thread

import numpy as np

from drone_capture.flight.optitrack_hold import _read_pose
from drone_capture.analysis._trajectory_chart import write_trajectory
from drone_capture.analysis.orbits import OrbitSource, compare_orbits
from drone_capture.config import (
    load_drone_config,
    load_offline_orbit_config,
    load_optitrack_config,
    load_trajectory_config,
    load_wifi_config,
)
from drone_capture.trajectory import TimedTrajectory, _angle_delta, plan_capture_trajectory
from scripts.reconstruction import reconstruct
from scripts.simulation.connection_recovery import Action
from scripts.simulation.orbit_simulation import CALIBRATION, SCENARIOS, Camera, Simulation
from scripts.simulation.recovery_tracking import RecoveryTracking
from scripts.simulation.recovery_watchdog import RecoveryWatchdog
from scripts.simulation.video_session import VideoSession

ROOT = Path(__file__).resolve().parents[2]


def _write(path, result):
    path.write_text(json.dumps(result, indent=2, allow_nan=False) + "\n", encoding="utf-8")


def _timing(values):
    if not values:
        return None
    return dict(zip(("median", "p95", "max"), np.round(np.percentile(values, [50, 95, 100]), 3).tolist()))


def _fly(sim, path, watch, camera, record, result):
    # Both virtual receivers publish in the simulator thread.
    receivers = (current_thread(), current_thread())
    costs, periods = [], []
    tail = deque(maxlen=21)
    with (record.output / "flight.csv").open("x", encoding="utf-8", newline="") as stream:
        flight = csv.writer(stream)
        flight.writerow(["elapsed", "tracking_valid", "pose_age", "x", "y", "z", "yaw",
                         "x_ref", "y_ref", "z_ref", "yaw_ref", "trajectory_time_s"])
        with ThreadPoolExecutor(max_workers=1, thread_name_prefix="orbit-camera") as video, watch:
            while True:
                start = time.perf_counter()
                now = sim.clock()
                snapshot = sim.snapshot()
                frame = video.submit(camera.frame, sim.tick, sim.plant.position, sim.plant.yaw)
                before = time.perf_counter()
                step = watch.step(snapshot, telemetry={"bat": sim.battery}, sdk_receivers=receivers,
                                  natnet_receivers=receivers, wifi_ready=sim.wifi,
                                  airborne=not sim.landed, controller_ready=True)
                costs.append((time.perf_counter() - before) * 1000)
                ref = step.reference
                pose = _read_pose(snapshot, now)
                measured = (0, *pose.position, pose.yaw) if pose else (None,) * 5
                flight.writerow((now, bool(pose), *measured, *ref.position, ref.yaw_deg, step.trajectory_time_s))
                result["elapsed_s"] = now
                result["progress"] = step.trajectory_time_s / path.duration
                result["holds"] += step.decision.action == Action.HOLD
                if step.decision.reason == "recovered":
                    result["ready_at_s"].append(now)
                if step.decision.action == Action.ABORT:
                    result["terminal"] = step.decision.reason
                if sim.scenario == "camera" and sim.tick == 25:
                    raise OSError("Simulated camera failure")
                samples = [snapshot.measurement] if snapshot.measurement else []
                record.submit_frame(samples, step, frame.result(timeout=2), now)
                # Freeze virtual time until this tick's asynchronous work has finished.
                watch.wait_idle()
                if not record.processed.wait(5):
                    raise TimeoutError("Capture writer stalled")
                if record.error:
                    raise RuntimeError("Capture writer failed") from record.error
                if step.decision.action == Action.ABORT:
                    break
                if step.trajectory_time_s >= path.duration:
                    result.setdefault("duration_s", now)
                    tail.append(bool(pose and step.capture_allowed and math.dist(pose.position, ref.position) <= 0.02
                                     and abs(_angle_delta(pose.yaw, ref.yaw_deg)) <= 3))
                    if now >= result["duration_s"] + 4:
                        result["completed"] = all(tail)
                        result["terminal"] = "completed" if all(tail) else "unsettled"
                        break
                sim.advance()
                periods.append((time.perf_counter() - start) * 1000)
    result.update(control_ms=_timing(costs), tick_ms=_timing(periods))


def _analyze(output, result):
    source = OrbitSource(output.name, output / "flight.csv", output / "capture_metadata.csv")
    report, = compare_orbits([source], output / "analysis")
    write_trajectory([(s.elapsed, s.position) for s in report.samples], output / "analysis/trajectory.html")
    summary = report.summary
    gap = summary["max_circular_gap_deg"]
    result.update(position_rmse_mm=1000 * summary["position_rmse_m"], yaw_rmse_deg=summary["yaw_rmse_deg"],
                  position_max_mm=1000 * max(s.position_error for s in report.samples if s.position is not None),
                  yaw_max_deg=max(s.yaw_error for s in report.samples if s.position is not None),
                  coverage_deg=360 - gap if gap is not None else 0,
                  tracking_valid_fraction=summary["tracking_valid_fraction"])
    if result["saved"]:
        work = output / "reconstruction"
        reconstruct.main([str(work), "sync", "--session", str(output)])
        result["matched"] = json.loads((work / "quality.json").read_text(encoding="utf-8"))["sync"]["matched"]


def acquire(output, *, config=ROOT / "config.yaml", scenario="healthy", adaptive=None, stages=()):
    """Run one synthetic acquisition, close all workers, then analyze and optionally reconstruct."""
    output = Path(output).resolve()
    if any(output.is_relative_to(ROOT / name) for name in ("_old", "data", ".venv", ".uv-cache", ".git")):
        raise ValueError("Choose a new simulation directory outside protected folders.")
    if scenario not in SCENARIOS or any(stage not in reconstruct.STAGES or stage == "sync" for stage in stages):
        raise ValueError("Invalid scenario or reconstruction stage.")
    available = {"sync"}
    prerequisites = {"dataset": "sparse", "dense": "sparse", "train": "dataset", "gaussian": "train",
                     "align": "dataset", "validate": "export"}
    for stage in stages:
        if (stage in available or prerequisites.get(stage, "sync") not in available
                or (stage == "export" and not {"align", "dense"} <= available)):
            raise ValueError(f"Duplicate stage or missing prerequisites for {stage}")
        available.add(stage)
    settings = load_offline_orbit_config(config)
    if adaptive is not None:
        if type(adaptive) is not bool:
            raise ValueError("Expected boolean adaptive.")
        settings["adaptive"] = adaptive
    geometry = load_trajectory_config(config)
    battery = load_drone_config(config)["min_battery"]
    body = load_optitrack_config(config)["rigid_body_id"]
    load_wifi_config(config)
    points = tuple(plan_capture_trajectory(**geometry))
    path = TimedTrajectory(points, **{k: settings[k] for k in ("speed_m_s", "yaw_rate_deg_s", "ramp_seconds")})
    views = [(t, p) for t, p in zip(path.waypoint_times, points) if p.capture]
    if path.duration + 4 >= settings["deadline_seconds"] or battery > 95:
        raise ValueError("Insufficient simulated flight time or battery.")
    sim = Simulation(path.at(0), body, settings["seed"], scenario)
    camera = Camera(geometry)

    def safe(pose):
        return pose.body == body and math.dist(pose.position, path.at(tracker.phase).position) < 0.075

    tracker = RecoveryTracking(path, flight_deadline=settings["deadline_seconds"], in_safe_zone=safe,
                               adaptive=settings["adaptive"])
    watch = RecoveryWatchdog(tracker, send_datagram=sim.send, reconnect_optitrack=sim.reconnect,
                             min_battery=battery, clock=sim.clock)
    record = VideoSession(output, views, CALIBRATION, clock=sim.clock, center_xz_m=geometry["center_xz_m"])
    result = {"synthetic": True, "scenario": scenario, "settings": settings, "trajectory": geometry, "body": body,
              "min_battery": battery, "planned": len(views), "planned_duration_s": path.duration,
              "completed": False, "success": False, "holds": 0, "ready_at_s": [], "matched": 0}
    started = time.perf_counter()
    tracing = tracemalloc.is_tracing()
    if not tracing:
        tracemalloc.start()
    try:
        try:
            with record:
                _write(output / "preflight.json", result)
                _fly(sim, path, watch, camera, record, result)
        finally:
            result.update(land_requested=sim.land_requested, simulated_landed=sim.landed,
                          workers_stopped=watch.stopped and not record.worker.is_alive(),
                          sdk_attempts=sim.attempts, natnet_restarts=sim.session, saved=len(record.saved),
                          missed=sorted(set(range(1, len(views) + 1)) - record.saved),
                          peak_traced_mib=round(tracemalloc.get_traced_memory()[1] / 2**20, 2),
                          wall_s=time.perf_counter() - started)
            if not tracing:
                tracemalloc.stop()
        if not result["workers_stopped"]:
            raise RuntimeError("Simulation workers still active")
        if result["ready_at_s"]:
            _analyze(output, result)
        result["acquired"] = (result["completed"] and sim.landed and result["saved"] == result["matched"] == len(views))
        if stages and result["saved"] >= 3:
            _write(output / "result.json", result)
            reconstruct.main([str(output / "reconstruction"), *stages, "--session", str(output)])
            result["reconstructed"] = list(stages)
        result["success"] = result["acquired"]
    except BaseException as exc:
        if record.worker.ident is not None:
            result.setdefault("terminal", "interrupted" if isinstance(exc, KeyboardInterrupt) else "failure")
            result["error"] = f"{type(exc).__name__}: {exc}"
            try:
                _write(output / "result.json", result)
            except OSError as error:
                exc.add_note(str(error))
        raise
    _write(output / "result.json", result)
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--config", type=Path, default=ROOT / "config.yaml")
    parser.add_argument("--scenario", choices=SCENARIOS, default="healthy")
    parser.add_argument("--compare", action="store_true", help="Run paired full fixed and adaptive orbits.")
    parser.add_argument("--reconstruct", nargs="+", choices=[s for s in reconstruct.STAGES if s != "sync"])
    args = parser.parse_args(argv)
    if args.compare and args.output.exists():
        raise FileExistsError(args.output)
    runs = []
    for mode in ("fixed", "adaptive") if args.compare else (None,):
        output = args.output / mode if mode else args.output
        runs.append(acquire(output, config=args.config, scenario=args.scenario,
                            adaptive=mode == "adaptive" if mode else None, stages=args.reconstruct or ()))
        print(json.dumps(runs[-1], indent=2))
    if args.compare:
        _write(args.output / "comparison.json", {"runs": runs, "completion_rate": sum(r["completed"] for r in runs) / 2})
    if not all(r["success"] for r in runs):
        raise SystemExit(1)


if __name__ == "__main__":
    main()

"""Real-time synthetic SDK video and feedback benchmark. No live transports."""

import argparse
from dataclasses import replace
from itertools import islice
import json
import math
from pathlib import Path
from threading import current_thread
import time
import tracemalloc

import cv2
import numpy as np

from drone_capture.capture.video_sync import VideoFrameSampler
from drone_capture.config import load_drone_config, load_trajectory_config
from drone_capture.models import OptiTrackSampleState, RC
from drone_capture.trajectory import TimedTrajectory, plan_capture_trajectory
from examples.drone.simulate_trajectory_segment import advance, pose
from scripts.connection_recovery import Action
from scripts.recovery_tracking import RecoveryTracking
from scripts.recovery_watchdog import RecoveryWatchdog
from scripts.video_session import VideoSession

CALIBRATION = dict(synthetic=True, relative_delay_seconds=0.0, translation_body_m=[0, 0, 0],
                   quaternion_body_from_camera_xyzw=[0, 0, 0, 1])


class _Reader:
    """Decode a synthetic 30 Hz JPEG source on the sampler thread."""

    def __init__(self):
        pattern = np.random.default_rng(42).integers(20, 230, (180, 240, 3), dtype=np.uint8)
        self.jpeg = cv2.imencode(".jpg", cv2.resize(pattern, (960, 720)))[1]
        self.start = time.perf_counter()
        self.index = -1
        self.cache = None
        self.decoded = 0

    @property
    def frame(self):
        index = int((time.perf_counter() - self.start) * 30)
        if index != self.index:
            self.index = index
            image = cv2.imdecode(self.jpeg, cv2.IMREAD_COLOR)
            cv2.putText(image, f"SYNTHETIC {index}", (40, 100), cv2.FONT_HERSHEY_SIMPLEX, 2, (0, 0, 0), 5)
            self.cache = cv2.cvtColor(image, cv2.COLOR_BGR2RGB)
            self.decoded += 1
        return self.cache


def benchmark(output, scenario="healthy", *, orbit=False):
    config = Path(__file__).resolve().parents[1] / "config.yaml"
    if orbit:
        points = list(plan_capture_trajectory(**load_trajectory_config(config)))
    else:
        # A short arc exercises translation and yaw in a few seconds of wall time.
        points = list(islice(plan_capture_trajectory(pattern="stacked_circles", center_xz_m=(0, 0),
                                                     radius_m=0.6, heights_y_m=(1,), view_count=360), 8))
    path = TimedTrajectory(points, speed_m_s=0.014, yaw_rate_deg_s=3, ramp_seconds=0.3)
    views = [(t, p) for t, p in zip(path.waypoint_times, points) if p.capture]
    battery = load_drone_config(config)["min_battery"]
    position = path.at(0).position
    yaw = math.radians(path.at(0).yaw_deg)
    origin = position
    radius = max(math.dist(origin, (p.x_m, p.y_m, p.z_m)) for p in points) + 0.075
    command = RC()
    session = 0
    stops = []
    owners = set()

    def send(data, receive):
        nonlocal command
        owners.add(current_thread())
        if data.startswith(b"rc "):
            command = RC(*map(int, data.split()[1:]))
        elif data in (b"land", b"emergency"):
            stops.append(data.decode())
        else:
            receive({b"command": b"ok", b"battery?": b"95"}[data])

    def reconnect():
        nonlocal session
        session += 1

    starts, costs = [], []
    holds = recoveries = 0
    receivers = (current_thread(), current_thread())
    record = VideoSession(output, views, CALIBRATION, clock=time.perf_counter)
    reader = _Reader()
    sampler = VideoFrameSampler(reader, clock=time.perf_counter)
    start = time.perf_counter()
    limit = path.duration + 8
    tracker = RecoveryTracking(path, flight_deadline=start + limit,
                               in_safe_zone=lambda p: math.dist(p.position, origin) < radius)
    watch = RecoveryWatchdog(tracker, send_datagram=send, reconnect_optitrack=reconnect,
                             min_battery=battery, clock=time.perf_counter)
    with record:
        sampler.start()
        try:
            with watch:
                previous = start
                for tick in range(math.ceil(limit * 20) + 1):
                    time.sleep(max(0, start + tick / 20 - time.perf_counter()))
                    now = time.perf_counter()
                    starts.append(now)
                    wifi = not ((scenario == "outage" and tick >= 25) or (scenario == "recover" and 25 <= tick < 32))
                    lost = scenario == "recover" and 27 <= tick < 33
                    invalid = scenario == "recover" and 65 <= tick < 69
                    old, old_yaw = position, yaw
                    applied = command if wifi else RC()
                    position = advance(old, yaw, applied)
                    yaw += math.radians(-0.38 * applied.yaw / 20)
                    samples = []
                    for fraction in (0.5, 1.0) if tick else (1.0,):
                        timestamp = previous + fraction * (now - previous)
                        xyz = tuple(a + (b - a) * fraction for a, b in zip(old, position))
                        snapshot = pose(2 * tick + int(fraction == 1), xyz, old_yaw + fraction * (yaw - old_yaw))
                        sample = replace(snapshot.measurement, received_monotonic_seconds=timestamp,
                                         source_timestamp_seconds=timestamp - start, session_generation=session,
                                         tracking_valid=not invalid, reported_tracking_valid=not invalid)
                        if not lost:
                            samples.append(sample)
                    previous = now
                    state = (OptiTrackSampleState.NO_DATA if lost else
                             OptiTrackSampleState.TRACKING_INVALID if invalid else OptiTrackSampleState.VALID)
                    snapshot = replace(snapshot, measurement=None if lost else sample, state=state)
                    step = watch.step(snapshot, telemetry={"bat": 95}, sdk_receivers=receivers,
                                      natnet_receivers=receivers, wifi_ready=wifi, airborne=True, controller_ready=True)
                    holds += step.decision.action == Action.HOLD
                    recoveries += step.decision.reason == "recovered"
                    record.submit(samples, step, sampler, now)
                    costs.append((time.perf_counter() - now) * 1000)
                    if step.decision.action == Action.ABORT or step.trajectory_time_s >= path.duration:
                        break
        finally:
            sampler.stop()
            sampler.wait()

    def timing(values):
        if not len(values):
            return None
        return dict(zip(("median", "p95", "max"), np.round(np.percentile(values, [50, 95, 100]), 3).tolist()))

    return dict(scenario=scenario, orbit=orbit, ticks=len(starts), holds=holds, recoveries=recoveries,
                terminal=step.decision.reason, completed=step.trajectory_time_s >= path.duration,
                stops=stops, owners=len(owners), natnet_restarts=session,
                workers_stopped=not any(t.is_alive() for t in (watch._sdk.thread, watch._natnet.thread, record.worker)),
                period_ms=timing(np.diff(starts) * 1000), control_ms=timing(costs),
                latency_ms=timing(record.latencies), decoded=reader.decoded,
                dropped=reader.decoded - 1 - (record.sequence - record.skipped),
                rejected=record.rejected, saved=len(record.saved), planned=len(views))


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("output", type=Path)
    parser.add_argument("--orbit", action="store_true", help="Simulate the complete configured path in real time.")
    parser.add_argument("--scenario", choices=("healthy", "recover", "outage"), default="healthy")
    args = parser.parse_args()
    tracemalloc.start()
    try:
        result = benchmark(args.output, args.scenario, orbit=args.orbit)
        result["peak_traced_mib"] = round(tracemalloc.get_traced_memory()[1] / 2**20, 2)
    finally:
        tracemalloc.stop()
    report = json.dumps(result, indent=2)
    (args.output / "result.json").write_text(report, encoding="utf-8")
    print(report)


if __name__ == "__main__":
    main()


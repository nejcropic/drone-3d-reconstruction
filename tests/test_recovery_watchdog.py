"""In-memory UDP, synthetic poses and controlled receiver/dispatch failures."""

from queue import Queue
from statistics import median, quantiles
from threading import Event, Thread, current_thread
import time
from types import SimpleNamespace

import pytest
from djitellopy import tello

from drone_capture.models import OptiTrackSampleState, OptiTrackSnapshot, RC
from scripts.simulation.connection_recovery import Action
from scripts.simulation.recovery_watchdog import RecoveryWatchdog
from test_recovery_tracking import pose, tracker


def wait_until(predicate):
    deadline = time.monotonic() + 2
    while not predicate():
        assert time.monotonic() < deadline
        time.sleep(0.001)


class Peer:
    def __init__(self):
        self.sent = []
        self.sent_at = []
        self.owners = set()
        self.answers = {b"command": b"ok", b"battery?": b"80"}
        self.block = None
        self.blocked = Event()
        self.release = Event()
        self.natnet_started = Event()
        self.natnet_release = Event()
        self.natnet_release.set()
        self.restarts = 0

    def send(self, packet, receive):
        self.owners.add(current_thread())
        self.sent_at.append(time.perf_counter())
        self.sent.append((packet, receive))
        if self.block and packet.startswith(self.block):
            self.blocked.set()
            assert self.release.wait(3)
        if packet in self.answers:
            receive(self.answers[packet])

    def reconnect(self):
        self.restarts += 1
        self.natnet_started.set()
        assert self.natnet_release.wait(3)

    @property
    def packets(self):
        return [packet for packet, callback in self.sent]


class Simulation:
    def __init__(self, clock):
        self.clock = clock
        self.peer = Peer()
        self.watch = RecoveryWatchdog(tracker(), clock=clock.monotonic, min_battery=50,
                                      send_datagram=self.peer.send, reconnect_optitrack=self.peer.reconnect)
        self.receivers = (current_thread(), current_thread())
        self.session = 0
        self.frame = 0

    def tick(self, *, sync=True, snapshot=None, **changes):
        self.frame += 1
        self.clock.seconds = round(self.clock.seconds + .05, 6)
        settings = dict(telemetry={"bat": 80}, sdk_receivers=self.receivers, natnet_receivers=self.receivers,
                        airborne=True, controller_ready=True, wifi_ready=True)
        settings.update(changes)
        result = self.watch.step(snapshot or pose(self.clock.seconds, self.frame, session=self.session), **settings)
        if sync:
            for call in (self.watch._rc, self.watch._probe, self.watch._restart, self.watch.stop_call):
                if call is not None:
                    wait_until(lambda: call.succeeded is not None)
        return result

    def run(self):
        for _ in range(15):
            result = self.tick()
            if result.capture_allowed:
                return result
        pytest.fail("No verified flight state")


@pytest.fixture
def sim(clock):
    sim = Simulation(clock)
    with sim.watch:
        try:
            yield sim
        finally:
            sim.peer.release.set()
            sim.peer.natnet_release.set()
    assert sim.peer.owners == {sim.watch._sdk.thread}
    assert not sim.watch._sdk.thread.is_alive()
    assert not sim.watch._natnet.thread.is_alive()


def test_no_packet_and_delayed_identical_reply_do_not_satisfy_next_attempt(sim):
    sim.peer.answers.clear()
    sim.tick()
    _, late = sim.peer.sent[0]
    for _ in range(10):
        sim.tick()
    assert sim.peer.packets == [b"command"] * 2
    late(b"ok")
    for _ in range(20):
        result = sim.tick()
        assert result.command is None and not result.capture_allowed
    assert result.decision.reason == "tello_attempts_exhausted"
    assert sim.peer.packets == [b"command"] * 3 + [b"land"]
    assert sim.tick().decision.action == Action.ABORT


@pytest.mark.parametrize("query,reply", [(b"command", b"not ok"), (b"battery?", b"8_0"), (b"command", b"\xff")])
def test_bad_probes_fail_closed(sim, query, reply):
    sim.peer.answers[query] = reply
    for _ in range(8):
        assert not sim.tick().capture_allowed
    assert sim.watch.fault == "invalid_reply"


def test_recovery_requires_post_probe_state_and_verified_flight_and_controller(sim):
    before = sim.run()
    cached = {"bat": 80}
    for _ in range(15):
        held = sim.tick(telemetry=cached)
    assert held.decision.action == Action.HOLD and held.command is None
    assert sim.watch.fault == "stale_telemetry"
    phase = held.trajectory_time_s
    assert phase >= before.trajectory_time_s
    assert sim.peer.packets.count(b"command") == 2
    for key in ("controller_ready", "airborne"):
        for _ in range(4):
            held = sim.tick(**{key: False})
            assert held.command == RC() and not held.capture_allowed
            assert held.trajectory_time_s == phase
    for _ in range(2):
        assert sim.tick().decision.action == Action.HOLD
    resumed = sim.tick()
    assert resumed.decision.reason == "recovered" and not resumed.capture_allowed
    assert resumed.trajectory_time_s == phase
    assert sim.tick().capture_allowed


def test_silent_command_path_with_continuous_telemetry(sim):
    sim.run()
    del sim.peer.answers[b"battery?"]
    for _ in range(32):
        result = sim.tick()
        if result.decision.action == Action.HOLD:
            break
    assert sim.watch.fault == "command_timeout"
    assert result.decision.reconnect_tello and result.command is None
    late = next(reply for packet, reply in reversed(sim.peer.sent) if packet == b"battery?")
    for _ in range(5):
        sim.tick()
    late(b"80")
    for _ in range(5):
        assert not sim.tick().capture_allowed
    sim.peer.answers[b"battery?"] = b"80"
    assert sim.run().capture_allowed


def test_simultaneous_loss_requires_new_natnet_session(sim):
    phase = sim.run().trajectory_time_s
    sim.peer.natnet_release.clear()
    missing = OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 0)
    held = sim.tick(snapshot=missing, telemetry={}, sync=False)
    assert held.decision.reconnect_optitrack and held.decision.reconnect_tello
    assert sim.peer.natnet_started.wait(1)
    wait_until(lambda: sim.watch._probe.succeeded)
    for _ in range(6):
        result = sim.tick(sync=False)
        if sim.watch._probe:
            wait_until(lambda: sim.watch._probe.succeeded)
        if sim.watch._rc:
            wait_until(lambda: sim.watch._rc.succeeded)
        assert not result.capture_allowed and result.trajectory_time_s == phase
    sim.peer.natnet_release.set()
    wait_until(lambda: sim.watch._restart.succeeded)
    for _ in range(4):
        assert not sim.tick().capture_allowed
    sim.session += 1
    assert sim.run().capture_allowed
    assert sim.peer.restarts == 1


def test_failed_natnet_reconnect_never_accepts_new_frames(sim):
    def failed():
        raise OSError("NatNet unavailable")

    sim.run()
    sim.watch._reconnect = failed
    result = sim.tick(natnet_receivers=(current_thread(), Thread()))
    assert result.decision.reconnect_optitrack
    sim.session += 1
    for _ in range(10):
        assert not sim.tick().capture_allowed


def test_wifi_return_requires_new_probes(sim):
    sim.run()
    count = len(sim.peer.sent)
    for _ in range(6):
        assert sim.tick(wifi_ready=False).command is None
    assert len(sim.peer.sent) == count
    assert sim.tick().decision.reconnect_tello
    sim.run()
    assert sim.peer.packets[count:count + 2] == [b"command", b"battery?"]


def test_blocked_heartbeat_does_not_queue_motion_or_accept_late_response(sim):
    sim.run()
    sim.peer.block = b"battery?"
    for _ in range(25):
        sim.tick(sync=False)
        wait_until(lambda: sim.watch._rc.succeeded)
        if sim.watch._probe:
            break
    assert sim.peer.blocked.wait(1)
    count = len(sim.peer.sent)
    for _ in range(12):
        held = sim.tick(sync=False)
        assert held.command is None and not held.capture_allowed
    assert sim.watch.fault == "command_timeout"
    sim.peer.release.set()
    wait_until(lambda: sim.watch._probe.succeeded is False)
    assert sim.watch._probe.reply is None
    sim.run()
    assert sim.peer.packets[count:count + 2] == [b"command", b"battery?"]


def test_queued_probe_cancelled_behind_late_rc_before_new_attempt(sim):
    sim.run()
    sim.peer.block = b"rc "
    sim.watch._next_battery = sim.clock.seconds
    sim.tick(sync=False)
    assert sim.peer.blocked.wait(1)
    pending = sim.watch._probe
    count = len(sim.peer.sent)
    assert sim.tick(sync=False).command is None
    sim.peer.release.set()
    wait_until(lambda: pending.succeeded is False)
    assert len(sim.peer.sent) == count
    sim.run()
    assert sim.peer.packets[count:count + 2] == [b"command", b"battery?"]


def test_deadline_crossed_during_guard_check_cannot_authorize_capture(sim):
    sim.run()
    sim.watch._tracking._in_safe_zone = lambda _: sim.clock.sleep(10) or True
    result = sim.tick()
    assert result.decision.reason == "control_deadline"
    assert not result.capture_allowed and result.command is None
    assert sim.peer.packets[-1] == b"land"


def test_control_exception_latches_abort_and_preserves_cause(sim):
    sim.run()

    def broken_guard(pose):
        raise ValueError("invalid zone")

    sim.watch._tracking._in_safe_zone = broken_guard
    with pytest.raises(ValueError, match="invalid zone"):
        sim.tick()
    assert sim.tick().decision.reason == "control_failure"
    assert sim.peer.packets[-1] == b"land"


def test_missing_markers_do_not_restart_transport(sim):
    sim.run()
    for _ in range(6):
        result = sim.tick(snapshot=pose(sim.clock.seconds, sim.frame, valid=False))
        assert not result.capture_allowed and result.command == RC()
    assert sim.peer.restarts == 0


@pytest.mark.parametrize("stop", ["land", "emergency"])
def test_blocked_rc_cannot_overlap_or_replay_and_operator_has_priority(sim, stop):
    sim.run()
    sim.peer.block = b"rc "
    phase = sim.tick(sync=False).trajectory_time_s
    assert sim.peer.blocked.wait(1)
    count = len(sim.peer.sent)
    for _ in range(20):
        held = sim.tick(sync=False)
        assert held.trajectory_time_s == phase and not held.capture_allowed and held.command is None
    assert sim.watch.fault == "rc_timeout"
    sim.watch.request_land()
    if stop == "emergency":
        sim.watch.request_emergency()
    assert sim.tick(sync=False).decision.action == Action.ABORT
    assert len(sim.peer.sent) == count
    sim.peer.release.set()
    wait_until(lambda: sim.watch.stop_call.succeeded)
    assert sim.peer.packets[count:] == [stop.encode()]


def test_five_second_cutoff_during_blocked_probe_and_natnet(sim):
    sim.peer.block = b"command"
    sim.peer.natnet_release.clear()
    sim.tick(sync=False, natnet_receivers=())
    assert sim.peer.blocked.wait(1) and sim.peer.natnet_started.wait(1)
    for _ in range(99):
        assert sim.tick(sync=False).decision.action == Action.HOLD
    assert sim.tick(sync=False).decision.reason == "recovery_timeout"
    sim.peer.release.set()
    sim.peer.natnet_release.set()
    wait_until(lambda: sim.watch.stop_call.succeeded)
    assert sim.peer.packets == [b"command", b"land"]
    assert sim.peer.restarts == 1


def test_flight_deadline_during_wifi_loss(sim):
    sim.run()
    sim.clock.seconds = 9.85
    assert not sim.tick(wifi_ready=False).capture_allowed
    assert sim.watch.fault == "wifi_unavailable"
    sim.tick(wifi_ready=False)
    assert sim.tick().decision.reason == "flight_deadline"
    assert sim.peer.packets[-1] == b"land"


@pytest.mark.parametrize("source", ["state", "query", "zone"])
def test_hard_safety_abort_latches_and_lands(sim, source):
    sim.run()
    if source == "state":
        result = sim.tick(telemetry={"bat": 49})
    elif source == "query":
        sim.peer.answers[b"battery?"] = b"49"
        for _ in range(25):
            result = sim.tick()
    else:
        result = sim.tick(snapshot=pose(sim.clock.seconds, sim.frame, x=.31), wifi_ready=False)
    assert result.decision.action == Action.ABORT
    assert not sim.tick().capture_allowed and sim.peer.packets[-1] == b"land"
    assert b"emergency" not in sim.peer.packets


@pytest.mark.parametrize("receiver", ["udp_response_receiver", "udp_state_receiver"])
def test_pinned_receiver_exit_detected_even_with_fresh_cache(sim, monkeypatch, receiver):
    packets = Queue()
    host = "192.0.2.1"

    def recvfrom(size):
        data = packets.get(timeout=2)
        if data is None:
            raise OSError("receiver failed")
        return data, (host, 8889)

    socket = SimpleNamespace(bind=lambda addr: None, recvfrom=recvfrom)
    monkeypatch.setattr(tello, "socket", SimpleNamespace(socket=lambda *args: socket, AF_INET=2, SOCK_DGRAM=2))
    monkeypatch.setattr(tello, "client_socket", socket, raising=False)
    cache = {"state": {}, "responses": []}
    monkeypatch.setattr(tello, "drones", {host: cache})
    thread = Thread(target=getattr(tello.Tello, receiver))
    thread.start()
    try:
        packets.put(b"bat:80;")
        wait_until(lambda: cache["state"] or cache["responses"])
        sim.run()
        assert sim.tick(sdk_receivers=(thread, current_thread())).capture_allowed
    finally:
        packets.put(None)
        thread.join(timeout=1)
    result = sim.tick(sdk_receivers=(thread, current_thread()))
    assert not result.capture_allowed and result.command is None
    assert sim.watch.fault == "sdk_receiver_stopped"
    assert sim.peer.packets.count(b"command") == 1


def test_wall_clock_timing():
    """Report observed timings, without imposing OS scheduling guarantees on CI."""
    peer = Peer()
    receivers = (current_thread(), current_thread())
    starts, costs = [], []
    session = 0
    start = time.perf_counter()
    watch = RecoveryWatchdog(tracker(start + 10), send_datagram=peer.send,
                             reconnect_optitrack=peer.reconnect, min_battery=50, clock=time.perf_counter)

    def tick(**overrides):
        time.sleep(max(0, start + len(starts) * .05 - time.perf_counter()))
        snapshot = pose(time.perf_counter(), len(starts), session=session)
        settings = dict(telemetry={"bat": 80}, sdk_receivers=receivers, natnet_receivers=receivers,
                        airborne=True, controller_ready=True, wifi_ready=True)
        settings.update(overrides)
        starts.append(time.perf_counter())
        result = watch.step(snapshot, **settings)
        costs.append((time.perf_counter() - starts[-1]) * 1000)
        assert result.decision.action != Action.ABORT
        return result

    def until_running():
        while not tick().capture_allowed:
            pass

    def report(name, fault_at, detected):
        until_running()
        print(f"{name} detection_ms={(detected - fault_at)*1000:.2f} "
              f"hold_to_capture_ms={(time.perf_counter() - detected)*1000:.2f}")

    with watch:
        until_running()
        wait_until(lambda: watch._rc.succeeded)
        peer.block = b"rc "
        tick()
        assert peer.blocked.wait(1)
        assert not tick(natnet_receivers=()).capture_allowed
        assert watch.fault == "rc_timeout"
        fault_at = peer.sent_at[-1]
        detected = time.perf_counter()
        for _ in range(5):
            assert not tick().capture_allowed
        session += 1
        peer.release.set()
        report("blocked_rc_and_natnet", fault_at, detected)

        cached = {"bat": 80}
        tick(telemetry=cached)
        fault_at = starts[-1]
        while tick(telemetry=cached).capture_allowed:
            pass
        assert watch.fault == "stale_telemetry"
        report("stale_state", fault_at, time.perf_counter())

        del peer.answers[b"battery?"]
        while tick().capture_allowed:
            pass
        assert watch.fault == "command_timeout"
        index = max(i for i, packet in enumerate(peer.packets) if packet == b"battery?")
        peer.answers[b"battery?"] = b"80"
        report("dropped_reply", peer.sent_at[index], time.perf_counter())

    intervals = [(b - a) * 1000 for a, b in zip(starts, starts[1:])]
    print(f"ticks={len(starts)} interval_ms={min(intervals):.3f}/{median(intervals):.3f}/{max(intervals):.3f} "
          f"step_ms={median(costs):.3f}/{quantiles(costs, n=20)[-1]:.3f}/{max(costs):.3f}")

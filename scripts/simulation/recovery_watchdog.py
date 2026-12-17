"""Offline 20 Hz communication watchdog. No live SDK, WLAN or flight entry point."""

from collections.abc import Callable
from dataclasses import dataclass
from threading import Condition, Event, Thread
import time

from drone_capture.hardware._sdk_link import PROBE_TIMEOUT, TelemetryMonitor, battery_percent, command_ack
from drone_capture.models import OptiTrackSampleState
from scripts.simulation.connection_recovery import Action


def _alive(receivers):
    return len(receivers) == 2 and all(t is not None and t.is_alive() for t in receivers)


@dataclass
class _Call:
    operation: Callable
    deadline: float
    clock: Callable
    succeeded: bool | None = None
    completed_at: float | None = None
    cancelled: bool = False
    reply: bytes | None = None

    def receive(self, data):
        # A distinct simulated UDP return endpoint for each request. Never
        # route an old datagram to the currently outstanding request.
        if self.reply is None and not self.cancelled and self.clock() < self.deadline:
            self.reply = data


class _Owner:
    """One persistent sender. Never hold the mailbox lock over a blocking call."""

    def __init__(self, clock, name):
        self._clock = clock
        self._condition = Condition()
        self._pending = []
        self._closing = False
        self.idle = Event()
        self.idle.set()
        self.thread = Thread(target=self._run, name=name, daemon=True)

    def submit(self, operation, deadline, *, priority=False):
        call = _Call(operation, deadline, self._clock)
        with self._condition:
            if priority:
                self._pending.clear()
            self._pending.append(call)
            self.idle.clear()
            self._condition.notify()
        return call

    def close(self):
        with self._condition:
            self._closing = True
            self._condition.notify()

    def _run(self):
        while True:
            with self._condition:
                self._condition.wait_for(lambda: self._pending or self._closing)
                if not self._pending:
                    return
                call = self._pending.pop(0)
            try:
                if call.cancelled or self._clock() >= call.deadline:
                    call.succeeded = False
                    continue
                call.operation(call.receive)
                call.completed_at = self._clock()
                call.succeeded = call.completed_at < call.deadline
            except Exception:
                call.succeeded = False
            finally:
                with self._condition:
                    if not self._pending:
                        self.idle.set()


class RecoveryWatchdog:
    """Drive RecoveryTracking with simulated UDP and passive receiver observations.

    Only the control thread calls step and requests stops. send_datagram takes
    (payload_bytes, reply_callback) and must model a separate return endpoint
    per query. reconnect_optitrack replaces the simulated NatNet stream.
    Both callbacks run on dedicated owners. No callback may operate real hardware.
    """

    def __init__(self, tracking, *, send_datagram, reconnect_optitrack, min_battery, clock=time.monotonic):
        if type(min_battery) is not int or not 1 <= min_battery <= 100:
            raise ValueError("Invalid battery limit.")
        self._tracking = tracking
        self._send = send_datagram
        self._reconnect = reconnect_optitrack
        self._min_battery = min_battery
        self._clock = clock
        self._sdk = _Owner(clock, "sim-sdk")
        self._natnet = _Owner(clock, "sim-natnet")
        self._monitor = TelemetryMonitor()
        self._verified = False
        self._rc = self._probe = self._restart = None
        self._query = None
        self._wait_state = None
        self._next_battery = None
        self._last_session = -1
        self._lost_session = -1
        self._terminal = None
        self.stop_call = None
        self.fault = "unverified"

    def __enter__(self):
        self._sdk.thread.start()
        self._natnet.thread.start()
        return self

    def wait_idle(self):
        """Virtual clock barrier only. Never wait for I/O in a real-time control loop."""
        for owner in (self._sdk, self._natnet):
            if not owner.idle.wait(2):
                raise TimeoutError("Simulated transport stalled.")

    @property
    def stopped(self):
        return not any(owner.thread.is_alive() for owner in (self._sdk, self._natnet))

    def __exit__(self, *exc):
        if self._terminal is None:
            self.request_land()
        for owner in (self._sdk, self._natnet):
            owner.close()
        for owner in (self._sdk, self._natnet):
            owner.thread.join(timeout=0.25)

    def _stop(self, reason, packet=b"land"):
        if self._terminal is None or packet == b"emergency":
            if self._restart is not None:
                self._restart.cancelled = True
            self.stop_call = self._sdk.submit(lambda receive: self._send(packet, receive),
                                              float("inf"), priority=True)
            self._terminal = self._tracking.abort(reason)
        return self._terminal

    def request_land(self):
        return self._stop("land_requested")

    def request_emergency(self):
        """Explicit manual request only. Never inferred from a watchdog fault."""
        return self._stop("manual_emergency", b"emergency")

    def _start_query(self, query, now):
        self._query = query
        self._probe = self._sdk.submit(lambda receive: self._send(query, receive),
                                       min(now + PROBE_TIMEOUT, self._tracking.deadline))

    def _invalidate(self, reason):
        for call in (self._probe, self._rc):
            if call is not None:
                call.cancelled = True
        self._verified = False
        self._wait_state = self._next_battery = None
        self._query = None
        self.fault = reason

    def _poll_sdk(self, now, telemetry, receivers_alive, wifi_ready):
        status = self._monitor.observe(telemetry, now)
        if status.battery_percent is not None and status.battery_percent < self._min_battery:
            return self._stop("low_battery")
        if not self._sdk.thread.is_alive():
            return self._stop("sdk_owner_stopped")
        if wifi_ready is not True:
            self._invalidate("wifi_unavailable")
        elif not receivers_alive:
            self._invalidate("sdk_receiver_stopped")
        elif self._verified and not status.fresh:
            self._invalidate("stale_telemetry")

        if self._rc is not None:
            sent = self._rc.succeeded
            if sent is False or (sent is None and now >= self._rc.deadline):
                self._invalidate("rc_timeout")
            if sent is not None:
                self._rc = None

        probe = self._probe
        if probe is not None:
            sent = probe.succeeded
            if sent is False or now >= probe.deadline:
                self._invalidate("command_timeout")
            if sent is None or (self._query is not None and probe.reply is None):
                return
            self._probe = None
            if self._query is not None:
                return self._check_reply(probe.reply, now, telemetry)
        elif self._wait_state is not None:
            if now >= self._wait_state:
                self._invalidate("telemetry_timeout")
            elif status.fresh:
                self._verified = True
                self._wait_state = self.fault = None
                self._next_battery = now + 1.0

    def _check_reply(self, data, now, telemetry):
        try:
            response = data.decode("ascii").strip()
            if self._query == b"command":
                command_ack(response)
                self._next_battery = now + 0.1
                return
            battery = battery_percent(response)
        except (ValueError, RuntimeError, AttributeError):
            self._invalidate("invalid_reply")
            return
        if battery < self._min_battery:
            return self._stop("low_battery")
        if self._verified:
            self._next_battery = now + 1.0
        else:
            # Establish a new baseline after both command probes.
            self._monitor = TelemetryMonitor()
            self._monitor.observe(telemetry, now)
            self._wait_state = now + PROBE_TIMEOUT

    def _natnet_lost(self, snapshot, receivers):
        measurement = snapshot.measurement
        if measurement is not None:
            self._last_session = max(self._last_session, measurement.session_generation)
        if (not _alive(receivers) or measurement is None
                or snapshot.state in (OptiTrackSampleState.NO_DATA, OptiTrackSampleState.STALE)):
            return True
        if self._restart is not None:
            if (not self._restart.succeeded or measurement.session_generation <= self._lost_session
                    or measurement.received_monotonic_seconds <= self._restart.completed_at):
                return True
            self._restart = None
        return False

    def step(self, snapshot, *, telemetry, sdk_receivers, natnet_receivers, wifi_ready,
             airborne, controller_ready):
        """Sample local caches only. Each receiver pair contains command and data threads."""
        if self._terminal is not None:
            return self._terminal
        try:
            now = self._clock()
            receivers_alive = _alive(sdk_receivers)
            stop = self._poll_sdk(now, telemetry, receivers_alive, wifi_ready)
            if stop is not None:
                return stop
            lost = self._natnet_lost(snapshot, natnet_receivers)
            sending = self._rc is not None or (self._probe is not None and self._probe.succeeded is None)
            recovering = not self._verified and (
                self._probe is not None or self._next_battery is not None or self._wait_state is not None
                or wifi_ready is not True or not receivers_alive)
            cutoff = self._tracking.deadline
            result = self._tracking.step(
                snapshot, now=now, tello_ready=self._verified, tello_attempt_busy=sending or recovering,
                optitrack_transport_lost=lost, resume_ready=airborne is True and controller_ready is True)
            decision = result.decision
            if decision.action == Action.ABORT:
                return self._stop(decision.reason)
            # The recovered step can clear the episode deadline. Check its
            # original cutoff again before publishing motion or capture.
            if self._clock() >= cutoff:
                return self._stop("control_deadline")
            deadline = self._tracking.deadline
            if decision.reconnect_optitrack:
                self._lost_session = self._last_session
                self._restart = self._natnet.submit(lambda _: self._reconnect(), deadline)
            if result.command is not None:
                data = ("rc %d %d %d %d" % result.command.channels).encode("ascii")
                self._rc = self._sdk.submit(lambda receive: self._send(data, receive), min(now + 0.025, deadline))
            if decision.reconnect_tello:
                self._start_query(b"command", now)
            elif self._next_battery is not None and now >= self._next_battery:
                self._next_battery = None
                self._start_query(b"battery?", now)
            return result
        except BaseException:
            self._stop("control_failure")
            raise

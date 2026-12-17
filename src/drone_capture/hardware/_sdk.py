"""Small synchronous adapter over the same DJITelloPy used by Jan's baseline.

One owner/thread per drone. SDK/RC channels use the drone's body frame, not
OptiTrack coordinates. This layer does not implement an external flight controller.
"""

from contextlib import contextmanager
from functools import partial
import logging
import math
from threading import Lock, current_thread
import time
from typing import Callable, Iterator, Protocol

from ..logging_config import _has_file_logging
from ..models import RC
from ..validation import validate_duration
from ._sdk_link import PROBE_TIMEOUT, TelemetryMonitor, battery_percent, command_ack

logger = logging.getLogger(__name__)

# Requested bitrate in Mbit/s; native stream resolution remains unchanged.
CAMERA_PROFILES = {1: 5, 2: 4, 3: 3, 4: 2, 5: 1}
_RC_PERIOD = 0.05
# A late slot only prolongs the previous RC packet; 0.25 s at the ±10 cap is about 3 cm.
_MAX_RC_LATENESS = 0.25
_RC_SEQUENCE_MAX_SAMPLES = 200
_sdk_registry_lock = Lock()


def _run_cleanup(cleanup: Callable[[], None], primary: BaseException | None = None) -> None:
    try:
        cleanup()
    except BaseException as failure:
        if primary is None:
            raise
        if getattr(failure, "preserve_drone_wifi", False) is True:
            primary.preserve_drone_wifi = True
        primary.add_note(f"Napaka med zaključevanjem: {failure}")
        for note in getattr(failure, "__notes__", ()):
            primary.add_note(note)
        logger.exception("Napaka med zaključevanjem.")


@contextmanager
def _cleanup_after(cleanup: Callable[[], None]):
    try:
        yield
    except BaseException as primary:
        _run_cleanup(cleanup, primary)
        raise
    else:
        cleanup()


class Backend(Protocol):
    def connect(self, wait_for_state: bool = True) -> None: ...
    def query_battery(self) -> int: ...
    def send_command_with_return(self, command: str, timeout: float) -> str: ...
    def get_current_state(self) -> dict: ...
    def takeoff(self, *, on_wait=None) -> None: ...
    def land(self) -> None: ...
    def emergency(self) -> None: ...
    def send_rc_control(self, lr: int, fb: int, ud: int, yaw: int) -> None: ...
    def end(self) -> None: ...
    def streamon(self) -> None: ...
    def streamoff(self) -> None: ...
    def get_frame_read(self) -> "FrameReader": ...
    def set_video_bitrate(self, bitrate: int) -> None: ...


class FrameReader(Protocol):
    @property
    def frame(self): ...
    def stop(self) -> None: ...


def create_backend(host: str) -> Backend:
    # Lazy import keeps help, dry-run and unit tests completely offline.
    from djitellopy.tello import Tello, drones

    class SessionTello(Tello):
        """One consumer of DJITelloPy 2.5.0's per-host response queue."""

        _next_send = 0.0
        takeoff_uncertain = False
        _takeoff_check = None

        def send_command_with_return(self, command, timeout=Tello.RESPONSE_TIMEOUT):
            # Upstream enforces integer timeouts, uses wall time, and accepts
            # queued replies from earlier requests. Keep its socket and receiver.
            now = time.monotonic()
            deadline = now + timeout
            if now < self._next_send:
                time.sleep(min(timeout, self._next_send - now))
            if time.monotonic() >= deadline:
                raise TimeoutError(f"SDK deadline before {command}")
            responses = self.get_own_udp_object()["responses"]
            responses.clear()
            self.send_command_without_return(command)
            self._next_send = time.monotonic() + self.TIME_BTW_COMMANDS
            while (remaining := deadline - time.monotonic()) > 0:
                if self._takeoff_check is not None:
                    self._takeoff_check()
                    remaining = deadline - time.monotonic()
                    if remaining <= 0:
                        break
                if responses:
                    self._next_send = time.monotonic() + self.TIME_BTW_COMMANDS
                    return responses.pop(0).decode("ascii").strip()
                time.sleep(min(0.01, remaining))
            raise TimeoutError(f"SDK response timeout for {command}")

        def send_control_command(self, command, timeout=Tello.RESPONSE_TIMEOUT):
            # The upstream substring check also accepts "not ok".
            response = self.send_command_with_return(command, timeout)
            if response.lower() != "ok":
                self.raise_result_error(command, response)
            return True

        def takeoff(self, *, on_wait=None):
            # A late takeoff reply can be indistinguishable from a LAND ACK.
            self.takeoff_uncertain = True
            try:
                self._takeoff_check = on_wait
                super().takeoff()
            finally:
                self._takeoff_check = None
            self.takeoff_uncertain = False

        def query_battery(self):
            return battery_percent(self.send_command_with_return("battery?"))

        def end(self):
            # Only the driver decides when to land. In particular, PRISTAL
            # after lost LAND replies must not cause another implicit LAND.
            with _sdk_registry_lock:
                self.is_flying = False
                try:
                    super().end()
                finally:
                    # A streamoff timeout must not leave the host registered.
                    drones.pop(host, None)

        def __del__(self):
            # A late upstream destructor can also unregister a newer session.
            pass

    Tello.LOGGER.propagate = _has_file_logging()
    if Tello.LOGGER.propagate:
        Tello.LOGGER.removeHandler(Tello.HANDLER)
        Tello.LOGGER.setLevel(logging.DEBUG)
    # Do not automatically repeat an unacknowledged takeoff.
    with _sdk_registry_lock:
        if host in drones:
            raise RuntimeError("SDK session already open for this host.")
        return SessionTello(host=host, retry_count=1)


class _SdkDriver:
    def __init__(
        self,
        host: str = "192.168.10.1",
        min_battery: int = 50,
        rc_limit: int = 20,
        *,
        camera_quality: int = 1,
        wait_for_state: bool = True,
        backend_factory: Callable[[str], Backend] = create_backend,
        clock: Callable[[], float] = time.monotonic,
        sleep: Callable[[float], None] = time.sleep,
    ):
        if type(min_battery) is not int or not 1 <= min_battery <= 100:
            raise ValueError("Meja baterije mora biti celo število od 1 do 100.")
        if type(rc_limit) is not int or not 1 <= rc_limit <= 100:
            raise ValueError("Omejitev RC mora biti celo število od 1 do 100.")
        self.host = host
        self.min_battery = min_battery
        self.rc_limit = rc_limit
        self._validate_camera_quality(camera_quality)
        self.camera_quality = camera_quality
        self._wait_for_state = wait_for_state
        self._factory = backend_factory
        self._clock, self._sleep = clock, sleep
        # Windows Python 3.11 monotonic() can advance in 15.625 ms steps.
        # Use a precise interval clock without changing the shared log time base.
        self._rc_clock = time.perf_counter if clock is time.monotonic else clock
        self._backend: Backend | None = None
        self._owner = None
        self._taking_off = False
        self._may_be_flying = False
        self._landing_pending = False
        self._flight_inhibited = False
        self._telemetry = TelemetryMonitor()

    def __enter__(self):
        if self._backend is not None:
            raise RuntimeError("Gonilnik je že odprt.")
        backend = self._factory(self.host)
        try:
            backend.connect(wait_for_state=self._wait_for_state)
        except BaseException as exc:
            _run_cleanup(backend.end, exc)
            raise
        self._owner = current_thread()
        self._backend = backend
        self._telemetry = TelemetryMonitor()
        return self

    def __exit__(self, exc_type, exc, traceback):
        _run_cleanup(self.close, exc)

    def _ready(self, *, during_takeoff=False) -> Backend:
        if self._backend is None:
            raise RuntimeError("Povezava ni odprta; uporabi 'with TelloDriver()'.")
        if self._owner is not current_thread():
            raise RuntimeError("SDK session requires its owner thread.")
        if self._taking_off and not during_takeoff:
            raise RuntimeError("SDK command blocked during takeoff.")
        return self._backend

    def status(self) -> dict:
        backend = self._ready()
        # query_battery sends battery? and requires a live response, unlike
        # get_battery(), which only reads the library's potentially old cache.
        battery = backend.query_battery()
        if type(battery) is not int or not 0 <= battery <= 100:
            raise RuntimeError(f"Neveljaven odgovor baterije: {battery!r}")
        return {"host": self.host, "battery_percent": battery,
                "telemetry_cached": dict(backend.get_current_state())}

    def telemetry_status(self, *, max_age_seconds=0.35):
        """Read the SDK cache without a command or a blocking network wait."""
        now = self._clock()
        state = self._ready(during_takeoff=True).get_current_state()
        return self._telemetry.observe(state, now, max_age_seconds=max_age_seconds,
                                       completed_at=self._clock())

    def reconnect(self, *, max_attempts=3, timeout_seconds=5.0) -> dict:
        """Re-enter SDK mode on the retained backend, not during active control.

        Only command-mode and battery probes are sent. A fresh state packet
        after the probes is required. This is not a flight-resume authorization.
        Never call this synchronous method from a control callback.
        """
        if (type(max_attempts) is not int or not 1 <= max_attempts <= 3
                or type(timeout_seconds) not in (int, float)
                or not math.isfinite(timeout_seconds) or not 0 < timeout_seconds <= 5):
            raise ValueError("Invalid SDK reconnect bounds.")
        backend = self._ready()
        if self._may_be_flying and not self._landing_pending:
            raise RuntimeError("Reconnect is not allowed during active flight control.")
        deadline = self._clock() + timeout_seconds
        attempts = 0
        last_error = "Recovery deadline expired."

        def probe(command):
            now = self._clock()
            probe_deadline = min(deadline, now + PROBE_TIMEOUT)
            remaining = probe_deadline - now
            if remaining <= 0:
                raise TimeoutError("SDK reconnect deadline expired.")
            response = backend.send_command_with_return(command, timeout=remaining)
            if self._clock() >= probe_deadline:
                raise TimeoutError("SDK reconnect deadline expired.")
            if not isinstance(response, str):
                raise RuntimeError("Invalid SDK response.")
            return response.strip()

        while attempts < max_attempts and self._clock() < deadline:
            attempts += 1
            started = self._clock()
            try:
                command_ack(probe("command"))
                battery = battery_percent(probe("battery?"))
                # Reject cache already present after the probes, even if valid.
                self._telemetry = TelemetryMonitor()
                self.telemetry_status()
                telemetry_deadline = min(deadline, self._clock() + PROBE_TIMEOUT)
                while (remaining := telemetry_deadline - self._clock()) > 0:
                    self._sleep(min(0.05, remaining))
                    if self._clock() >= telemetry_deadline:
                        break
                    status = self.telemetry_status()
                    if status.fresh and self._clock() < telemetry_deadline:
                        return dict(connected=True, attempts=attempts, battery_percent=battery,
                                    telemetry_age_upper_bound_seconds=status.age_upper_bound_seconds,
                                    landing_pending=self._landing_pending)
                raise TimeoutError("No new telemetry after SDK probes.")
            except Exception as exc:
                last_error = str(exc)
                logger.warning("SDK reconnect attempt %s/%s: %s", attempts, max_attempts, last_error)
            if attempts < max_attempts:
                remaining = min(started + 0.5, deadline) - self._clock()
                if remaining > 0:
                    self._sleep(remaining)
        raise TimeoutError(f"SDK reconnect failed after {attempts} attempts: {last_error}")

    def check_rc(self, command: RC) -> None:
        if self._flight_inhibited:
            raise RuntimeError("Po varnostni prekinitvi RC ni več dovoljen.")
        if max(abs(v) for v in command.channels) > self.rc_limit:
            raise ValueError(f"RC presega nastavljeno omejitev ±{self.rc_limit}.")

    @staticmethod
    def _validate_camera_quality(quality: int) -> None:
        if type(quality) is not int or quality not in CAMERA_PROFILES:
            raise ValueError("Kakovost kamere mora biti celo število od 1 do 5.")

    def set_camera_quality(self, quality: int) -> bool:
        """Request bitrate before camera(); False means firmware rejected the command."""
        self._validate_camera_quality(quality)
        backend = self._ready()
        bitrate = CAMERA_PROFILES[quality]
        try:
            backend.set_video_bitrate(bitrate)
        except Exception as exc:
            if "unknown command" not in str(exc).lower():
                raise RuntimeError(f"Nastavitev kakovosti kamere ni uspela: {exc}") from exc
            logger.warning(
                "Firmware ne podpira setbitrate. Profil %s NI uporabljen; "
                "kamera bo uporabljala privzeto bitno hitrost in izvorno ločljivost.", quality
            )
            return False
        self.camera_quality = quality
        logger.info("Profil kamere %s: %s Mbit/s (SDK potrjeno).", quality, bitrate)
        return True

    @contextmanager
    def camera(self) -> Iterator[FrameReader]:
        """Start video without takeoff. Reader frames use RGB channel order."""
        backend = self._ready()
        self.set_camera_quality(self.camera_quality)
        reader = None

        def stop_camera() -> None:
            # Stop the stream even when decoder initialization failed.
            with _cleanup_after(lambda: reader.stop() if reader is not None else None):
                backend.streamoff()

        with _cleanup_after(stop_camera):
            backend.streamon()
            reader = backend.get_frame_read()
            yield reader

    @contextmanager
    def flight(self, *, before_takeoff=None, during_takeoff=None,
               require_landing_confirmation=False) -> Iterator["_SdkDriver"]:
        backend = self._ready()
        if during_takeoff is not None and not callable(during_takeoff):
            raise TypeError("during_takeoff must be callable.")
        if self._may_be_flying or self._flight_inhibited:
            raise RuntimeError("Let je že aktiven ali varnostno blokiran.")
        battery = self.status()["battery_percent"]
        if battery < self.min_battery:
            raise RuntimeError(f"Baterija {battery}% je pod mejo {self.min_battery}%.")
        if before_takeoff is not None:
            # Finish SDK command pacing before checking time-sensitive inputs.
            self._sleep(0.1)
            before_takeoff()
            if self._ready() is not backend or self._flight_inhibited or self._may_be_flying:
                raise RuntimeError("SDK session changed during preflight.")

        def finish():
            try:
                self._land_if_flying()
            finally:
                if require_landing_confirmation:
                    self._retain_for_recovery()

        def supervise():
            during_takeoff()
            if self._flight_inhibited:
                raise self._recovery_error()

        # Set BEFORE takeoff: a lost ACK does not prove the drone stayed down.
        self._may_be_flying = True
        with _cleanup_after(finish):
            try:
                self._taking_off = True
                if during_takeoff is None:
                    backend.takeoff()
                else:
                    backend.takeoff(on_wait=supervise)
            finally:
                self._taking_off = False
            yield self

    def pulse(self, command: RC, seconds: float) -> None:
        """Repeat a bounded RC pulse at 20 Hz, then zero all channels.

        Call inside flight(). The owner must keep executing; this is not an
        independent watchdog and cannot handle a killed/frozen process.
        """
        self.check_rc(command)
        validate_duration(seconds)
        with self._rc_session() as backend:
            deadline = self._clock() + seconds
            while self._clock() < deadline:
                self.check_rc(command)
                backend.send_rc_control(*command.channels)
                self._sleep(min(_RC_PERIOD, max(0.0, deadline - self._clock())))

    def rc_sequence(self, commands: list[RC] | tuple[RC, ...]) -> None:
        if not isinstance(commands, (list, tuple)) or not 1 <= len(commands) <= _RC_SEQUENCE_MAX_SAMPLES:
            raise ValueError(f"RC zaporedje mora biti seznam ali terka z 1–{_RC_SEQUENCE_MAX_SAMPLES} vzorci.")
        samples = tuple(commands)
        for command in samples:
            if not isinstance(command, RC):
                raise ValueError("Vzorec zaporedja mora biti RC.")
            self.check_rc(command)
        self._dispatch_rc(iter(samples).__next__, len(samples))

    def rc_feedback(self, sample: Callable[[], RC | None], *, on_dispatch=None, on_dispatch_timed=None,
                    flight_deadline=None, max_lateness_s=None) -> None:
        """Stop on None. A controller that never finishes must fail closed."""
        self._dispatch_rc(sample, on_dispatch=on_dispatch, on_dispatch_timed=on_dispatch_timed,
                          flight_deadline=flight_deadline, max_lateness_s=max_lateness_s)

    def _dispatch_rc(self, sample, sequence_length=None, on_dispatch=None, on_dispatch_timed=None,
                     flight_deadline=None, max_lateness_s=None) -> None:
        if max_lateness_s is None:
            max_lateness_s = _RC_PERIOD / 2
        elif (flight_deadline is None or type(max_lateness_s) not in (int, float)
              or not _RC_PERIOD / 2 <= max_lateness_s <= _MAX_RC_LATENESS):
            raise ValueError("Invalid RC lateness bound.")
        count = sequence_length or _RC_SEQUENCE_MAX_SAMPLES
        with self._rc_session() as backend:
            start = self._rc_clock()
            if flight_deadline is not None:
                if type(flight_deadline) not in (int, float) or not math.isfinite(flight_deadline):
                    raise ValueError("Invalid RC deadline.")
                count = max(0, math.ceil((flight_deadline - self._clock()) / _RC_PERIOD))

            def check_slot(stage):
                if flight_deadline is not None and self._clock() >= flight_deadline:
                    raise TimeoutError("RC flight deadline reached.")
                now = self._rc_clock()
                if now >= scheduled + max_lateness_s:
                    raise TimeoutError(f"Zamujen termin RC po {index}/{count} vzorcih "
                                       f"({stage}, {(now - scheduled) * 1000:.2f} ms).")

            for index in range(count):
                scheduled = start + index * _RC_PERIOD
                remaining = scheduled - self._rc_clock()
                if remaining > 0:
                    self._sleep(remaining)
                check_slot("before sample")
                command = sample()
                if command is None:
                    return
                started_at = None
                try:
                    if not isinstance(command, RC):
                        raise ValueError("Vzorec mora biti RC.")
                    self.check_rc(command)
                    if not self._may_be_flying or self._backend is not backend:
                        raise RuntimeError("Let ni več aktiven.")
                    check_slot("before send")
                    if on_dispatch_timed is not None:
                        started_at = self._clock()
                    backend.send_rc_control(*command.channels)
                except BaseException as error:
                    if started_at is not None:
                        ended_at = self._clock()
                        _run_cleanup(partial(on_dispatch_timed, command, "failed", started_at, ended_at), error)
                    if on_dispatch is not None:
                        _run_cleanup(partial(on_dispatch, command, "failed"), error)
                    raise
                if started_at is not None:
                    on_dispatch_timed(command, "completed", started_at, self._clock())
                if on_dispatch is not None:
                    on_dispatch(command, "completed")
            if flight_deadline is not None:
                raise TimeoutError("RC flight deadline reached.")
            remaining = start + count * _RC_PERIOD - self._rc_clock()
            if remaining > 0:
                self._sleep(remaining)
            if sequence_length is None:
                raise TimeoutError("Krmilnik ni zaključil v 200 vzorcih RC.")

    @contextmanager
    def _rc_session(self) -> Iterator[Backend]:
        backend = self._ready()
        if not self._may_be_flying or self._flight_inhibited:
            raise RuntimeError("RC je dovoljen samo v aktivnem, neblokiranem letu.")

        def neutralize():
            if self._may_be_flying and not self._flight_inhibited and self._backend is backend:
                backend.send_rc_control(0, 0, 0, 0)

        with _cleanup_after(neutralize):
            yield backend

    @property
    def landing_pending(self) -> bool:
        return self._landing_pending

    def _retain_for_recovery(self) -> None:
        self._may_be_flying = True
        self._landing_pending = True
        self._flight_inhibited = True

    def _recovery_error(self) -> RuntimeError:
        error = RuntimeError("SDK pristanek NI potrjen; potrebna je fizična potrditev operaterja.")
        error.preserve_drone_wifi = True
        return error

    def emergency_stop(self) -> None:
        """Explicit operator command only; no acknowledgement or landing confirmation."""
        backend = self._ready(during_takeoff=True)
        if not self._may_be_flying:
            raise RuntimeError("Ni aktivnega leta ali nepotrjenega pristanka.")
        self._retain_for_recovery()
        logger.critical("Ročni EMERGENCY: ukaz ne potrjuje ustavitve motorjev.")
        backend.emergency()

    def confirm_landed(self) -> None:
        """Operator has physically verified ground contact and stopped motors."""
        self._ready()
        if not self._landing_pending:
            raise RuntimeError("Ni SDK pristanka, ki čaka na potrditev.")
        self._landing_pending = False
        self._may_be_flying = False
        # Keep the flight inhibit until a new driver instance is created.

    def land(self) -> None:
        backend = self._ready()
        # Even Ctrl+C during neutralization must reach the landing attempt.
        with _cleanup_after(lambda: self._request_land(backend)):
            try:
                # Abort an unanswered takeoff directly into LAND, never via RC.
                if not self._flight_inhibited and getattr(backend, "takeoff_uncertain", False) is not True:
                    backend.send_rc_control(0, 0, 0, 0)
            except Exception:
                logger.exception("Pošiljanje RC=0 ni uspelo; vseeno poskušam pristati.")

    def _request_land(self, backend) -> None:
        try:
            for attempt in range(2):
                try:
                    backend.land()
                except Exception:
                    logger.exception("Pristanek ni potrjen (poskus %s/2).", attempt + 1)
                    continue
                if self._landing_pending:
                    return
                if getattr(backend, "takeoff_uncertain", False) is True:
                    raise self._recovery_error()
                self._may_be_flying = False
                return
            raise self._recovery_error()
        except BaseException as exc:
            self._retain_for_recovery()
            exc.preserve_drone_wifi = True
            raise

    def _land_if_flying(self) -> None:
        if self._landing_pending:
            raise self._recovery_error()
        if self._may_be_flying:
            self.land()

    def close(self) -> None:
        if self._backend is None:
            return
        self._ready()
        self._land_if_flying()
        try:
            self._backend.end()
        finally:
            self._backend = None
            self._owner = None

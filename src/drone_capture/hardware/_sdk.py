"""Small synchronous adapter over the same DJITelloPy used by Jan's baseline.

One owner/thread per drone. SDK/RC channels use the drone's body frame, not
OptiTrack coordinates. This layer does not implement an external flight controller.
"""

from contextlib import contextmanager
import logging
import math
import time
from typing import Callable, Iterator, Protocol

from ..logging_config import _has_file_logging
from ..models import RC
from ..validation import validate_duration
from ._sdk_link import TelemetryMonitor

logger = logging.getLogger(__name__)

# Requested bitrate in Mbit/s; native stream resolution remains unchanged.
CAMERA_PROFILES = {1: 5, 2: 4, 3: 3, 4: 2, 5: 1}
_RC_PERIOD = 0.05
_RC_SEQUENCE_MAX_SAMPLES = 200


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
    def takeoff(self) -> None: ...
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
    from djitellopy import Tello

    Tello.LOGGER.propagate = _has_file_logging()
    if Tello.LOGGER.propagate:
        Tello.LOGGER.removeHandler(Tello.HANDLER)
        Tello.LOGGER.setLevel(logging.DEBUG)
    # Do not automatically repeat an unacknowledged takeoff.
    return Tello(host=host, retry_count=1)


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
        self._backend: Backend | None = None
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
        self._backend = backend
        self._telemetry = TelemetryMonitor()
        return self

    def __exit__(self, exc_type, exc, traceback):
        _run_cleanup(self.close, exc)

    def _ready(self) -> Backend:
        if self._backend is None:
            raise RuntimeError("Povezava ni odprta; uporabi 'with TelloDriver()'.")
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
        state = self._ready().get_current_state()
        return self._telemetry.observe(state, now, max_age_seconds=max_age_seconds)

    def reconnect(self, *, max_attempts=3, timeout_seconds=5.0) -> dict:
        """Re-enter SDK mode on the retained backend, not during active control.

        Only command-mode and battery probes are sent. A fresh state packet
        after the probes is required. This is not a flight-resume authorization.
        The upstream UDP wait can overshoot its requested timeout; do not call
        this synchronous method from a control callback.
        """
        if (type(max_attempts) is not int or not 1 <= max_attempts <= 3
                or not math.isfinite(timeout_seconds) or not 0 < timeout_seconds <= 5):
            raise ValueError("Invalid SDK reconnect bounds.")
        backend = self._ready()
        if self._may_be_flying and not self._landing_pending:
            raise RuntimeError("Reconnect is not allowed during active flight control.")
        deadline = self._clock() + timeout_seconds
        attempts = 0
        last_error = "Recovery deadline expired."

        def probe(command):
            remaining = deadline - self._clock()
            if remaining <= 0:
                raise TimeoutError("SDK reconnect deadline expired.")
            response = backend.send_command_with_return(command, timeout=min(0.5, remaining))
            if self._clock() >= deadline:
                raise TimeoutError("SDK reconnect deadline expired.")
            if not isinstance(response, str):
                raise RuntimeError("Invalid SDK response.")
            return response.strip()

        while attempts < max_attempts and self._clock() < deadline:
            attempts += 1
            started = self._clock()
            try:
                if probe("command").lower() != "ok":
                    raise RuntimeError("SDK command mode not acknowledged.")
                battery = probe("battery?")
                if not battery.isascii() or not battery.isdecimal() or not 0 <= int(battery) <= 100:
                    raise RuntimeError("Invalid SDK battery response.")
                # Reject cache already present after the probes, even if valid.
                self._telemetry = TelemetryMonitor()
                self.telemetry_status()
                telemetry_deadline = min(deadline, self._clock() + 0.5)
                while self._clock() < telemetry_deadline:
                    self._sleep(min(0.05, telemetry_deadline - self._clock()))
                    if self._clock() >= telemetry_deadline:
                        break
                    status = self.telemetry_status()
                    if status.fresh and self._clock() < deadline:
                        return dict(connected=True, attempts=attempts, battery_percent=int(battery),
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
    def flight(self) -> Iterator["_SdkDriver"]:
        backend = self._ready()
        if self._may_be_flying or self._flight_inhibited:
            raise RuntimeError("Let je že aktiven ali varnostno blokiran.")
        battery = self.status()["battery_percent"]
        if battery < self.min_battery:
            raise RuntimeError(f"Baterija {battery}% je pod mejo {self.min_battery}%.")
        # Set BEFORE takeoff: a lost ACK does not prove the drone stayed down.
        self._may_be_flying = True
        with _cleanup_after(self._land_if_flying):
            backend.takeoff()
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

    def rc_feedback(self, sample: Callable[[], RC | None], *, on_dispatch=None, on_dispatch_timed=None) -> None:
        """Stop on None. A controller that never finishes must fail closed."""
        self._dispatch_rc(sample, on_dispatch=on_dispatch, on_dispatch_timed=on_dispatch_timed)

    def _dispatch_rc(self, sample, sequence_length=None, on_dispatch=None, on_dispatch_timed=None) -> None:
        count = sequence_length or _RC_SEQUENCE_MAX_SAMPLES
        with self._rc_session() as backend:
            start = self._clock()
            for index in range(count):
                scheduled = start + index * _RC_PERIOD
                remaining = scheduled - self._clock()
                if remaining > 0:
                    self._sleep(remaining)
                deadline = scheduled + _RC_PERIOD / 2
                if self._clock() >= deadline:
                    raise TimeoutError(f"Zamujen termin RC po {index}/{count} vzorcih.")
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
                    if self._clock() >= deadline:
                        raise TimeoutError(f"Zamujen termin RC po {index}/{count} vzorcih.")
                    if on_dispatch_timed is not None:
                        started_at = self._clock()
                    backend.send_rc_control(*command.channels)
                except BaseException as error:
                    if started_at is not None:
                        ended_at = self._clock()
                        _run_cleanup(lambda: on_dispatch_timed(command, "failed", started_at, ended_at), error)
                    if on_dispatch is not None:
                        _run_cleanup(lambda cmd=command: on_dispatch(cmd, "failed"), error)
                    raise
                if started_at is not None:
                    on_dispatch_timed(command, "completed", started_at, self._clock())
                if on_dispatch is not None:
                    on_dispatch(command, "completed")
            remaining = start + count * _RC_PERIOD - self._clock()
            if remaining > 0:
                self._sleep(remaining)
            if sequence_length is None:
                raise TimeoutError("Krmilnik ni zaključil v 200 vzorcih RC.")

    @contextmanager
    def _rc_session(self) -> Iterator[Backend]:
        backend = self._ready()
        if not self._may_be_flying or self._flight_inhibited:
            raise RuntimeError("RC je dovoljen samo v aktivnem, neblokiranem letu.")
        with _cleanup_after(lambda: backend.send_rc_control(0, 0, 0, 0)):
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
        backend = self._ready()
        if not self._may_be_flying:
            raise RuntimeError("Ni aktivnega leta ali nepotrjenega pristanka.")
        self._retain_for_recovery()
        logger.critical("Ročni EMERGENCY: ukaz ne potrjuje ustavitve motorjev.")
        backend.emergency()

    def confirm_landed(self) -> None:
        """Operator has physically verified ground contact and stopped motors."""
        if not self._landing_pending:
            raise RuntimeError("Ni SDK pristanka, ki čaka na potrditev.")
        self._landing_pending = False
        self._may_be_flying = False
        # Keep the flight inhibit until a new driver instance is created.

    def land(self) -> None:
        backend = self._ready()
        try:
            # A failed zero command must never prevent the actual landing command.
            try:
                backend.send_rc_control(0, 0, 0, 0)
            except Exception:
                logger.exception("Pošiljanje RC=0 ni uspelo; vseeno poskušam pristati.")
            for attempt in range(2):
                try:
                    backend.land()
                    if not self._landing_pending:
                        self._may_be_flying = False
                    return
                except Exception:
                    logger.exception("Pristanek ni potrjen (poskus %s/2).", attempt + 1)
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
        self._land_if_flying()
        try:
            self._backend.end()
        finally:
            self._backend = None

"""Small synchronous adapter over the same DJITelloPy used by Jan's baseline.

One owner/thread per drone. SDK/RC channels use the drone's body frame, not
OptiTrack coordinates. This layer does not implement an external flight controller.
"""

from contextlib import contextmanager
import logging
import time
from typing import Callable, Iterator, Protocol

from ..models import RC
from ..validation import validate_duration

logger = logging.getLogger(__name__)

# Requested bitrate in Mbit/s; native stream resolution remains unchanged.
CAMERA_PROFILES = {1: 5, 2: 4, 3: 3, 4: 2, 5: 1}


class Backend(Protocol):
    def connect(self, wait_for_state: bool = True) -> None: ...
    def query_battery(self) -> int: ...
    def get_current_state(self) -> dict: ...
    def takeoff(self) -> None: ...
    def land(self) -> None: ...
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

    # DJITelloPy installs its own handler; do not also emit via the root logger.
    Tello.LOGGER.propagate = False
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
        self._connected = False
        self._may_be_flying = False

    def __enter__(self):
        if self._backend is not None:
            raise RuntimeError("Gonilnik je že odprt.")
        self._backend = self._factory(self.host)
        try:
            self._backend.connect(wait_for_state=self._wait_for_state)
            self._connected = True
        except BaseException:
            self.close()
            raise
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()

    def _ready(self) -> Backend:
        if not self._connected or self._backend is None:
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

    def check_rc(self, command: RC) -> None:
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
        try:
            backend.streamon()
            reader = backend.get_frame_read()
            yield reader
        finally:
            # Stop the stream even when decoder initialization failed.
            try:
                backend.streamoff()
            finally:
                if reader is not None:
                    reader.stop()

    @contextmanager
    def flight(self) -> Iterator["_SdkDriver"]:
        backend = self._ready()
        if self._may_be_flying:
            raise RuntimeError("Let je že aktiven ali pristanek še ni potrjen.")
        battery = self.status()["battery_percent"]
        if battery < self.min_battery:
            raise RuntimeError(f"Baterija {battery}% je pod mejo {self.min_battery}%.")
        # Set BEFORE takeoff: a lost ACK does not prove the drone stayed down.
        self._may_be_flying = True
        try:
            backend.takeoff()
            yield self
        finally:
            self.land()

    def pulse(self, command: RC, seconds: float) -> None:
        """Repeat a bounded RC pulse at 20 Hz, then zero all channels.

        Call inside flight(). The owner must keep executing; this is not an
        independent watchdog and cannot handle a killed/frozen process.
        """
        self.check_rc(command)
        validate_duration(seconds)
        backend = self._ready()
        if not self._may_be_flying:
            raise RuntimeError("RC je dovoljen samo v aktivnem flight() bloku.")
        deadline = self._clock() + seconds
        try:
            while self._clock() < deadline:
                backend.send_rc_control(*command.channels)
                self._sleep(min(0.05, max(0.0, deadline - self._clock())))
        finally:
            backend.send_rc_control(0, 0, 0, 0)

    def land(self) -> None:
        backend = self._ready()
        # A failed zero command must never prevent the actual landing command.
        try:
            backend.send_rc_control(0, 0, 0, 0)
        except Exception:
            logger.exception("Pošiljanje RC=0 ni uspelo; vseeno poskušam pristati.")
        for attempt in range(2):
            try:
                backend.land()
                self._may_be_flying = False
                return
            except Exception:
                logger.exception("Pristanek ni potrjen (poskus %s/2).", attempt + 1)
        raise RuntimeError("Pristanek NI potrjen po dveh poskusih.")

    def close(self) -> None:
        if self._backend is None:
            return
        try:
            if self._may_be_flying:
                self.land()
        finally:
            try:
                self._backend.end()
            finally:
                self._backend = None
                self._connected = False

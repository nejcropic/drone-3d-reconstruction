"""Native JPEG capture and connection lifecycle, with optional guarded hover."""

from contextlib import contextmanager
from dataclasses import dataclass
from io import BytesIO
import logging
import math
from threading import Event, Lock
import time

from PIL import Image

from ._photo_backend import create_photo_backend
from ._photo_errors import PhotoConnectionTimeout, _photo_transfer_timeout

logger = logging.getLogger(__name__)


@dataclass(frozen=True)
class Photo:
    jpeg: bytes
    width: int
    height: int
    transfer_seconds: float
    first_data_seconds: float | None = None
    data_transfer_seconds: float | None = None
    validation_seconds: float = 0.0
    data_packets: int | None = None
    duplicate_packets: int | None = None
    request_id: str | None = None


class _PhotoDriver:
    """One serial photograph at a time; a timeout requires reconnecting."""

    def __init__(self, host="192.168.10.1", photo_quality="high", *, backend_factory=create_photo_backend):
        if photo_quality not in ("high", "low"):
            raise ValueError("Kakovost fotografije mora biti 'high' ali 'low'.")
        self.host = host
        self.photo_quality = photo_quality
        self._factory = backend_factory
        self._backend = None
        self._subscriptions = []
        self._received = Event()
        self._lock = Lock()
        self._pending = False
        self._failed = False
        self._jpeg = None
        self._last_sent_quality = None
        self._request_sequence = 0
        self._hover = None
        self._skip_initial_quality_on_open = False

    def _on_file(self, event, sender, data, **kwargs):
        # TelloPy's event dispatcher is shared across instances.
        if sender is self._backend and self._pending and not self._received.is_set():
            self._jpeg = bytes(data)
            self._received.set()

    def _on_connection_event(self, event, sender, **kwargs):
        if sender is self._backend:
            for name in ("EVENT_CONNECTED", "EVENT_DISCONNECTED"):
                if event is getattr(self._backend, name, None):
                    self._backend.record_connection_event(name.removeprefix("EVENT_").lower(), **kwargs)
                    return

    def __enter__(self):
        if self._backend is not None:
            raise RuntimeError("Povezava za fotografije je že odprta.")
        self._backend = self._factory()
        self._last_sent_quality = None
        try:
            self._backend.tello_addr = (self.host, 8889)
            self._backend.subscribe(self._backend.EVENT_FILE_RECEIVED, self._on_file)
            self._subscriptions.append((self._backend.EVENT_FILE_RECEIVED, self._on_file))
            for event_name in ("EVENT_CONNECTED", "EVENT_DISCONNECTED"):
                event = getattr(self._backend, event_name, None)
                if event is not None:
                    self._backend.subscribe(event, self._on_connection_event)
                    self._subscriptions.append((event, self._on_connection_event))
            logger.info("TelloPy: native povezava na %s:8889 (native UDP), čakam do 10 s ...", self.host)
            connection_started_ns = time.perf_counter_ns()
            try:
                self._backend.connect()
                self._backend.wait_for_connection(10.0)
            except Exception as exc:
                if not isinstance(exc, TimeoutError) and getattr(exc, "msg", None) != "timeout":
                    raise
                elapsed = (time.perf_counter_ns() - connection_started_ns) / 1_000_000_000
                raise PhotoConnectionTimeout(
                    "Native povezava TelloPy ni bila potrjena v 10 s (pred zajemom fotografije). "
                    "Preveri UDP 9000, druge Tello odjemalce in ponovni zagon drona.",
                    {
                        "failure_kind": "native_connection_timeout", "phase": "connection",
                        "request_id": None,
                        "settings": {"host": self.host, "photo_quality": self.photo_quality,
                                     "timeout_seconds": 10.0, "local_port": 9000},
                        "elapsed_seconds": elapsed, "file_notification_received": None,
                        "waited_seconds": elapsed,
                        "file_size_notifications": None, "announced_file_size_bytes": None,
                        "first_fragment_seconds": None, "last_fragment_seconds": None,
                        "last_fragment_before_timeout_seconds": None, "total_fragments": None,
                        "duplicate_fragments": None, "unique_received_bytes": None,
                        "missing_fragments": None, "missing_bytes": None,
                    },
                ) from exc
            if not self._skip_initial_quality_on_open:
                self.set_photo_quality(self.photo_quality)
            self._failed = False
        except BaseException:
            self.close()
            raise
        return self

    def set_photo_quality(self, quality: str) -> None:
        """Request on-drone JPEG quality using the aTello native command.

        aTello maps High/Low to 1/0 for command 0x0037, packet type 0x68.
        TelloPy's public send_packet_data does not wait for a matching ACK;
        successful sending alone does not confirm the firmware applied it.
        Source: https://github.com/Kragrathea/TelloLib (Tello.cs, SettingsActivity.cs)
        """
        if quality not in ("high", "low"):
            raise ValueError("Kakovost fotografije mora biti 'high' ali 'low'.")
        if self._backend is None:
            raise RuntimeError("Povezava za fotografije ni odprta.")
        if self._pending:
            raise RuntimeError("Med prenosom fotografije ni mogoče spreminjati kakovosti.")
        if quality == self._last_sent_quality:
            return
        if self._backend.send_packet_data(0x0037, type=0x68, payload=bytes([int(quality == "high")])) is False:
            raise RuntimeError("Nastavitve kakovosti JPEG ni bilo mogoče poslati.")
        self.photo_quality = quality
        self._last_sent_quality = quality
        logger.info("Zahtevana kakovost JPEG: %s; uporabo preveri s primerjavo fotografij.", quality)

    def take_photo(self, timeout=30.0) -> Photo:
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Timeout mora biti pozitivno koncno stevilo.")
        if self._backend is None or self._failed:
            raise RuntimeError("Najprej odpri novo povezavo za fotografije.")
        if not self._lock.acquire(blocking=False):
            raise RuntimeError("Prejsnja fotografija se se prenasa.")
        try:
            self._received.clear()
            self._jpeg = None
            if self._last_sent_quality is None:
                self.set_photo_quality(self.photo_quality)
            self._pending = True
            self._request_sequence += 1
            request_id = f"native-photo-{self._request_sequence:04d}"
            started_ns = time.perf_counter_ns()
            settings = {"host": self.host, "photo_quality": self.photo_quality,
                        "remote_port": 8889, "local_port": 9000,
                        "timeout_seconds": timeout, "protocol": "native"}
            if hasattr(type(self._backend), "begin_photo_metrics"):
                self._backend.begin_photo_metrics(request_id, started_ns, settings)
            if self._backend.take_picture() is False:
                raise RuntimeError("Ukaza za fotografiranje ni bilo mogoce poslati.")
            wait_started_ns = time.perf_counter_ns()
            if self._hover is None:
                received = self._received.wait(timeout)
            else:
                deadline = time.monotonic() + timeout
                received = False
                try:
                    while not received and time.monotonic() < deadline:
                        self._hover.check()
                        received = self._received.wait(
                            min(0.1, max(0, deadline - time.monotonic())))
                    self._hover.check()
                except RuntimeError as exc:
                    self._annotate_hover_abort(exc, request_id, settings, started_ns,
                                               wait_started_ns)
                    raise
            waited_seconds = (time.perf_counter_ns() - wait_started_ns) / 1_000_000_000
            if not received:
                elapsed = (time.perf_counter_ns() - started_ns) / 1_000_000_000
                raise self._transfer_timeout(request_id, settings, started_ns, elapsed, waited_seconds)
            elapsed = (time.perf_counter_ns() - started_ns) / 1_000_000_000
            jpeg = self._jpeg
            validation_started_ns = time.perf_counter_ns()
            with Image.open(BytesIO(jpeg)) as image:
                if image.format != "JPEG":
                    raise ValueError("Prejeta datoteka ni JPEG fotografija.")
                width, height = image.size
                image.verify()
            validation_seconds = (time.perf_counter_ns() - validation_started_ns) / 1_000_000_000
            metrics = (self._backend.get_photo_metrics()
                       if hasattr(type(self._backend), "get_photo_metrics") else {})
            first, last = metrics.get("first_ns"), metrics.get("last_ns")
            return Photo(jpeg, width, height, elapsed,
                         max(0.0, (first - started_ns) / 1_000_000_000) if first is not None else None,
                         (last - first) / 1_000_000_000 if first is not None and last is not None else None,
                         validation_seconds, metrics.get("packets"), metrics.get("duplicates"), request_id)
        except BaseException:
            # Late file callbacks must not be mistaken for the next photograph.
            self._failed = True
            raise
        finally:
            self._pending = False
            self._lock.release()

    def _transfer_timeout(self, request_id, settings, started_ns, elapsed_seconds, waited_seconds):
        metrics = {}
        if hasattr(type(self._backend), "get_photo_metrics"):
            metrics = self._backend.get_photo_metrics() or {}
        return _photo_transfer_timeout(metrics, request_id, settings, started_ns,
                                       elapsed_seconds, waited_seconds)

    def _annotate_hover_abort(self, error, request_id, settings, started_ns, wait_started_ns):
        elapsed = (time.perf_counter_ns() - started_ns) / 1_000_000_000
        waited = (time.perf_counter_ns() - wait_started_ns) / 1_000_000_000
        diagnostic = self._transfer_timeout(request_id, settings, started_ns, elapsed, waited).diagnostics
        diagnostic["photo_transport_failure_kind"] = diagnostic.get("failure_kind")
        diagnostic["failure_kind"] = "photo_aborted_by_native_flight_guard"
        diagnostic["flight_guard_error"] = str(error)
        diagnostic["flight_guard_diagnostics"] = getattr(error, "diagnostics", None)
        error.diagnostics = diagnostic

    @contextmanager
    def hover_for_photos(self, min_battery, *, ground_confirmed=False,
                         max_seconds=90, telemetry_timeout=3, laboratory_landing_retries=False):
        from ._native_hover import _NativeHover
        if self._hover is not None:
            raise RuntimeError("Native let je že aktiven.")
        guard = _NativeHover(self._backend, min_battery,
                             ground_confirmed=ground_confirmed, max_seconds=max_seconds,
                             telemetry_timeout=telemetry_timeout)
        guard._laboratory_landing_retries = laboratory_landing_retries
        self._hover = guard
        try:
            with guard.flight():
                yield
        finally:
            if getattr(guard, "landing_unconfirmed", False) is not True:
                self._hover = None

    def confirm_hover_landed(self):
        """Release retained native resources after operator confirms physical landing."""
        if self._hover is None or not self._hover.landing_unconfirmed:
            raise RuntimeError("Ni odprt native pristanek, ki caka na potrditev operaterja.")
        self._hover.confirm_operator_landed()
        self._hover = None

    def preflight_snapshot(self, min_battery, *, timeout=5.0):
        if self._backend is None:
            raise RuntimeError("Native telemetrijska povezava ni odprta.")
        from ._native_hover import _NativeHover
        probe = _NativeHover(self._backend, min_battery)
        return probe.snapshot_preflight(timeout=timeout)

    def close(self):
        if self._hover is not None and getattr(self._hover, "landing_unconfirmed", False) is True:
            error = RuntimeError(
                "Native foto povezava ostane odprta, dokler operater fizicno ne potrdi pristanka.")
            error.preserve_drone_wifi = True
            raise error
        backend = self._backend
        if backend is None:
            return
        self._pending = False
        cleanup_error = None
        try:
            for event, handler in self._subscriptions:
                try:
                    backend.unsubscribe(event, handler)
                except BaseException as exc:
                    cleanup_error = cleanup_error or exc
        finally:
            self._subscriptions.clear()
            try:
                backend.quit()
            finally:
                self._backend = None
        if cleanup_error is not None:
            raise cleanup_error

    def __exit__(self, exc_type, exc, traceback):
        self.close()

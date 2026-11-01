"""Native still-photo capture via TelloPy, separate from the SDK flight driver.

Use on the ground, with other Tello clients closed. No takeoff command is sent.
"""

from dataclasses import dataclass
from io import BytesIO
import math
import struct
from threading import Event, Lock, current_thread
import time

from PIL import Image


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


def create_photo_backend(local_port=9000):
    import tellopy

    class PhotoBackend(tellopy.Tello):
        """Photo-only lifecycle adapter for pinned TelloPy 0.7.0.

        Upstream starts anonymous non-daemon workers and quit() does not join
        them. Override its mangled worker hooks to own cleanup explicitly.
        """

        def __init__(self):
            self.photo_metrics = None
            self._metrics_lock = Lock()
            self._receiver_started = Event()
            self._receiver_thread = None
            super().__init__(port=local_port)

        def begin_photo_metrics(self):
            with self._metrics_lock:
                self.photo_metrics = {"started": time.monotonic(), "first": None,
                                      "last": None, "packets": 0, "duplicates": 0,
                                      "seen": set()}

        def get_photo_metrics(self):
            with self._metrics_lock:
                return dict(self.photo_metrics or {})

        def recv_file_data(self, data, recv_time=None):
            # Observe only; original fragment assembly and ACKs are unchanged.
            if len(data) >= 12:
                filenum, chunk, fragment, size = struct.unpack("<HLLH", data[:12])
                if len(data) >= 12 + size and filenum in self.file_recv:
                    now = time.monotonic()
                    with self._metrics_lock:
                        metrics = self.photo_metrics
                        if metrics is not None:
                            key = (filenum, chunk, fragment)
                            metrics["packets"] += 1
                            metrics["duplicates"] += int(key in metrics["seen"])
                            metrics["seen"].add(key)
                            if metrics["first"] is None:
                                metrics["first"] = now
                            metrics["last"] = now
            return super().recv_file_data(data, recv_time)

        def _Tello__recv_thread(self):
            self._receiver_thread = current_thread()
            self._receiver_started.set()
            try:
                super()._Tello__recv_thread()
            finally:
                self.sock.close()

        def _Tello__video_thread(self):
            # No video decoding or video socket is needed to receive JPEG files.
            return

        def quit(self):
            super().quit()
            if not self._receiver_started.wait(1.0):
                raise RuntimeError("Sprejemna nit TelloPy se ni zagnala.")
            if current_thread() is not self._receiver_thread:
                # Upstream recvfrom timeout is 2 s; wait here before interpreter
                # shutdown rather than leaving Python to wait on the worker.
                self._receiver_thread.join(timeout=3.0)
                if self._receiver_thread.is_alive():
                    raise RuntimeError("Sprejemna nit TelloPy se ni ustavila v 3 s.")

    drone = PhotoBackend()
    drone.set_loglevel(drone.LOG_WARN)
    return drone


class _PhotoDriver:
    """One serial photograph at a time; a timeout requires reconnecting."""

    def __init__(self, host="192.168.10.1", photo_quality="high", *, backend_factory=create_photo_backend):
        if photo_quality not in ("high", "low"):
            raise ValueError("Kakovost fotografije mora biti 'high' ali 'low'.")
        self.host = host
        self.photo_quality = photo_quality
        self._factory = backend_factory
        self._backend = None
        self._received = Event()
        self._lock = Lock()
        self._pending = False
        self._failed = False
        self._jpeg = None
        self._last_sent_quality = None

    def _on_file(self, event, sender, data, **kwargs):
        # TelloPy's event dispatcher is shared across instances.
        if sender is self._backend and self._pending and not self._received.is_set():
            self._jpeg = bytes(data)
            self._received.set()

    def __enter__(self):
        if self._backend is not None:
            raise RuntimeError("Povezava za fotografije je že odprta.")
        self._backend = self._factory()
        self._last_sent_quality = None
        try:
            self._backend.tello_addr = (self.host, 8889)
            self._backend.subscribe(self._backend.EVENT_FILE_RECEIVED, self._on_file)
            print(f"TelloPy: native povezava na {self.host}:8889 (lokalni UDP 9000), čakam do 10 s ...", flush=True)
            self._backend.connect()
            try:
                self._backend.wait_for_connection(10.0)
            except Exception as exc:
                if not isinstance(exc, TimeoutError) and getattr(exc, "msg", None) != "timeout":
                    raise
                raise TimeoutError(
                    "Native povezava TelloPy ni bila potrjena v 10 s (pred zajemom fotografije). "
                    "Če SDK status deluje, preveri UDP 9000 za trenutni Python, zapri druge "
                    "Tello odjemalce in izklopi/vklopi dron pred ponovnim poskusom."
                ) from exc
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
        print(f"Zahtevana kakovost JPEG: {quality}; uporabo preveri s primerjavo fotografij.")

    def take_photo(self, timeout=30.0) -> Photo:
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("Timeout mora biti pozitivno končno število.")
        if self._backend is None or self._failed:
            raise RuntimeError("Najprej odpri novo povezavo za fotografije.")
        if not self._lock.acquire(blocking=False):
            raise RuntimeError("Prejšnja fotografija se še prenaša.")
        try:
            self._received.clear()
            self._jpeg = None
            self._pending = True
            if hasattr(type(self._backend), "begin_photo_metrics"):
                self._backend.begin_photo_metrics()
            started = time.monotonic()
            if self._backend.take_picture() is False:
                raise RuntimeError("Ukaza za fotografiranje ni bilo mogoče poslati.")
            if not self._received.wait(timeout):
                raise TimeoutError("Fotografija ni prispela v celoti; ponovno zaženi primer.")
            elapsed = time.monotonic() - started
            jpeg = self._jpeg
            validation_started = time.monotonic()
            with Image.open(BytesIO(jpeg)) as image:
                if image.format != "JPEG":
                    raise ValueError("Prejeta datoteka ni JPEG fotografija.")
                width, height = image.size
                image.verify()
            validation_seconds = time.monotonic() - validation_started
            metrics = (self._backend.get_photo_metrics()
                       if hasattr(type(self._backend), "get_photo_metrics") else {})
            first, last = metrics.get("first"), metrics.get("last")
            return Photo(jpeg, width, height, elapsed,
                         max(0.0, first - started) if first is not None else None,
                         last - first if first is not None and last is not None else None,
                         validation_seconds, metrics.get("packets"), metrics.get("duplicates"))
        except BaseException:
            # Late file callbacks must not be mistaken for the next photograph.
            self._failed = True
            raise
        finally:
            self._pending = False
            self._lock.release()

    def close(self):
        backend = self._backend
        if backend is None:
            return
        self._pending = False
        try:
            backend.unsubscribe(backend.EVENT_FILE_RECEIVED, self._on_file)
        finally:
            try:
                backend.quit()
            finally:
                self._backend = None

    def __exit__(self, exc_type, exc, traceback):
        self.close()

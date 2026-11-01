"""Native still-photo capture via TelloPy, separate from the SDK flight driver.

Use on the ground, with other Tello clients closed. No takeoff command is sent.
"""

from contextlib import contextmanager
from dataclasses import dataclass
from io import BytesIO
import logging
import math
import struct
from threading import Event, Lock, current_thread
import time

from PIL import Image

from ._photo_errors import PhotoCaptureTimeout, PhotoConnectionTimeout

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


def _observe_file_size_packet(metrics, data, command_id):
    if len(data) < 7 or struct.unpack("<H", data[5:7])[0] != command_id:
        return
    payload = data[9:-2] if len(data) >= 11 else b""
    metrics["file_notification_received"] = True
    metrics["file_size_notifications"] += 1
    if len(payload) >= 7:
        size, filenum = struct.unpack("<xLH", payload[:7])
        metrics["announcements"].append({"file_number": filenum, "announced_size_bytes": size})


def _record_fragment_metrics(metrics, filenum, chunk, fragment, size, now_ns):
    key = (filenum, chunk, fragment)
    metrics["packets"] += 1
    metrics["duplicates"] += int(key in metrics["seen"])
    metrics["seen"].add(key)
    if metrics["first_ns"] is None:
        metrics["first_ns"] = now_ns
    metrics["last_ns"] = now_ns
    accepted_key = (filenum, chunk, fragment % 8)
    if accepted_key in metrics["accepted_fragments"]:
        metrics["duplicate_fragments"] += 1
    else:
        metrics["accepted_fragments"].add(accepted_key)
        metrics["unique_received_bytes"] += size


def create_photo_backend(local_port=9000):
    import tellopy
    from tellopy._internal.tello import (LAND_CMD, STICK_CMD, TAKEOFF_CMD,
                                         TELLO_CMD_FILE_SIZE, TAKE_PICTURE_COMMAND)
    from tellopy._internal.protocol import (FLIGHT_MSG, TELLO_CMD_FILE_DATA,
                                            TELLO_CMD_FILE_COMPLETE)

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
            self._receiver_exception = None
            self._connection_events = []
            self._last_file_completion = []
            self._last_flight_payload = None
            self._flight_command_packets = []
            self._flight_command_responses = []
            super().__init__(port=local_port)

        def begin_photo_metrics(self, request_id, started_ns, settings):
            with self._metrics_lock:
                self.photo_metrics = {
                    "request_id": request_id, "started_ns": started_ns, "settings": dict(settings),
                    "file_notification_received": False, "file_size_notifications": 0,
                    "announcements": [], "first_ns": None, "last_ns": None,
                    "packets": 0, "duplicates": 0, "duplicate_fragments": 0, "seen": set(),
                    "accepted_fragments": set(), "unique_received_bytes": 0,
                    "outgoing_photo_command": None, "photo_command_response": None,
                    "previous_file_completion": list(self._last_file_completion),
                    "received_packets": 0, "valid_drone_packets": 0,
                    "last_packet_ns": None, "telemetry_packets": 0,
                    "last_telemetry_ns": None, "connection_events": list(self._connection_events),
                    "receiver_thread_started": self._receiver_started.is_set(),
                    "receiver_thread_alive": None, "receiver_exception": self._receiver_exception,
                }

        def record_connection_event(self, event_name, **kwargs):
            event = {"event": event_name, "time_ns": time.perf_counter_ns(),
                     "state": str(self.state) if getattr(self, "state", None) is not None else None}
            with self._metrics_lock:
                self._connection_events.append(event)
                if self.photo_metrics is not None:
                    self.photo_metrics["connection_events"].append(event)

        def get_photo_metrics(self):
            with self._metrics_lock:
                metrics = self.photo_metrics or {}
                result = {key: list(value) if isinstance(value, list) else value
                        for key, value in metrics.items() if key not in ("seen", "accepted_fragments")}
                thread = self._receiver_thread
                result["receiver_thread_started"] = self._receiver_started.is_set()
                result["receiver_thread_alive"] = thread.is_alive() if thread is not None else None
                result["receiver_exception"] = self._receiver_exception
                return result

        def get_last_flight_payload(self):
            with self._metrics_lock:
                return self._last_flight_payload

        def get_flight_command_packets(self):
            with self._metrics_lock:
                return [dict(item) for item in self._flight_command_packets]

        def get_flight_command_responses(self):
            with self._metrics_lock:
                return [dict(item) for item in self._flight_command_responses]

        def send_packet(self, pkt):
            """Observe outgoing capture command while delegating the exact packet."""
            flight_record = None
            try:
                raw = bytes(pkt.get_buffer())
                if len(raw) >= 11:
                    command_id = struct.unpack("<H", raw[5:7])[0]
                    if command_id in (TAKEOFF_CMD, LAND_CMD, STICK_CMD):
                        flight_record = {
                            "command": {TAKEOFF_CMD: "takeoff", LAND_CMD: "land", STICK_CMD: "stick"}[command_id],
                            "command_id": command_id, "sequence_id": struct.unpack("<H", raw[7:9])[0],
                            "packet_type": raw[4], "payload_hex": raw[9:-2].hex(),
                            "monotonic_ns": time.perf_counter_ns(), "send_result": None,
                            "response": None,
                        }
                        with self._metrics_lock:
                            self._flight_command_packets.append(flight_record)
                if len(raw) >= 9 and struct.unpack("<H", raw[5:7])[0] == TAKE_PICTURE_COMMAND:
                    with self._metrics_lock:
                        if self.photo_metrics is not None:
                            self.photo_metrics["outgoing_photo_command"] = {
                                "time_ns": time.perf_counter_ns(), "command_id": TAKE_PICTURE_COMMAND,
                                "sequence_id": struct.unpack("<H", raw[7:9])[0],
                                "send_result": None,
                            }
            except Exception:
                # Diagnostics must not interfere with protocol transmission.
                pass
            result = super().send_packet(pkt)
            try:
                raw = bytes(pkt.get_buffer())
                if flight_record is not None:
                    with self._metrics_lock:
                        flight_record["send_result"] = result
                        flight_record["send_completed_monotonic_ns"] = time.perf_counter_ns()
                cmd = struct.unpack("<H", raw[5:7])[0] if len(raw) >= 11 else None
                payload = raw[9:-2]
                completion = None
                if cmd == TELLO_CMD_FILE_DATA and len(payload) == 7 and payload[0] == 1:
                    flag, filenum, chunk = struct.unpack("<BHL", payload)
                    completion = {"kind": "final_data_ack", "file_number": filenum, "chunk": chunk}
                elif cmd == TELLO_CMD_FILE_COMPLETE and len(payload) == 6:
                    filenum, size = struct.unpack("<HL", payload)
                    completion = {"kind": "file_complete", "file_number": filenum, "size_bytes": size}
                if completion is not None:
                    completion.update(time_ns=time.perf_counter_ns(), send_result=result)
                    with self._metrics_lock:
                        if completion["kind"] == "final_data_ack":
                            self._last_file_completion = []
                        self._last_file_completion = (self._last_file_completion + [completion])[-2:]
            except Exception:
                pass  # Passive diagnostics never change transmission behavior.
            with self._metrics_lock:
                outgoing = (self.photo_metrics or {}).get("outgoing_photo_command")
                if outgoing is not None and outgoing.get("send_result") is None:
                    outgoing["send_result"] = result
            return result

        def _Tello__process_packet(self, data, recv_time):
            # Observe packets, then delegate the original bytes exactly once.
            now_ns = time.perf_counter_ns()
            command_id = sequence_id = None
            if len(data) >= 9 and data[0] == 0xCC:
                command_id = struct.unpack("<H", data[5:7])[0]
                sequence_id = struct.unpack("<H", data[7:9])[0]
            if command_id == FLIGHT_MSG and len(data) >= 35:
                with self._metrics_lock:
                    self._last_flight_payload = (recv_time, bytes(data[9:-2]))
            with self._metrics_lock:
                metrics = self.photo_metrics
                if metrics is not None:
                    metrics["received_packets"] += 1
                    metrics["last_packet_ns"] = now_ns
                    _observe_file_size_packet(metrics, data, TELLO_CMD_FILE_SIZE)
            try:
                result = super()._Tello__process_packet(data, recv_time)
            except BaseException as exc:
                self._receiver_exception = {"type": type(exc).__name__, "message": str(exc),
                                            "time_ns": time.perf_counter_ns()}
                raise
            with self._metrics_lock:
                metrics = self.photo_metrics
                if metrics is not None and result is True:
                    metrics["valid_drone_packets"] += 1
                    if command_id is not None:
                        if command_id == FLIGHT_MSG:
                            metrics["telemetry_packets"] += 1
                            metrics["last_telemetry_ns"] = now_ns
                if command_id in (TAKEOFF_CMD, LAND_CMD):
                    match = next((item for item in reversed(self._flight_command_packets)
                                 if item["command_id"] == command_id
                                 and item["sequence_id"] == sequence_id), None)
                    response = {
                        "monotonic_ns": now_ns, "command_id": command_id,
                        "sequence_id": sequence_id, "correlated": match is not None,
                        "parser_accepted": result is True,
                        "status": "generic_ack_semantics_unknown" if result is True else "not_accepted",
                        "payload_hex": bytes(data[9:-2]).hex() if len(data) >= 11 else None,
                    }
                    self._flight_command_responses.append(response)
                    if match is not None:
                        match["response"] = response
                # TelloPy returns False for unhandled commands, including 0x0030.
                # Correlation is an observation, not proof of a successful ACK.
                if metrics is not None:
                    outgoing = metrics.get("outgoing_photo_command")
                    if (len(data) >= 11 and outgoing is not None
                            and command_id == outgoing["command_id"]
                            and sequence_id == outgoing["sequence_id"]):
                        metrics["photo_command_response"] = {
                            "time_ns": now_ns, "command_id": command_id,
                            "sequence_id": sequence_id, "correlated": True,
                            "parser_accepted": result is True, "payload_hex": bytes(data[9:-2]).hex(),
                            "status": "unknown_protocol_semantics",
                        }
            return result

        def recv_file_data(self, data, recv_time=None):
            # Observe only; original fragment assembly and ACKs are unchanged.
            if len(data) >= 12:
                filenum, chunk, fragment, size = struct.unpack("<HLLH", data[:12])
                if len(data) >= 12 + size and filenum in self.file_recv:
                    now_ns = time.perf_counter_ns()
                    with self._metrics_lock:
                        metrics = self.photo_metrics
                        if metrics is not None:
                            _record_fragment_metrics(metrics, filenum, chunk, fragment, size, now_ns)
            return super().recv_file_data(data, recv_time)

        def _Tello__recv_thread(self):
            self._receiver_thread = current_thread()
            self._receiver_started.set()
            try:
                super()._Tello__recv_thread()
            except BaseException as exc:
                self._receiver_exception = {"type": type(exc).__name__, "message": str(exc),
                                            "time_ns": time.perf_counter_ns()}
                raise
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
        self._request_sequence = 0
        self._hover = None
        self._skip_initial_quality_on_open = False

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
            for event_name in ("EVENT_CONNECTED", "EVENT_DISCONNECTED"):
                event = getattr(self._backend, event_name, None)
                if event is not None:
                    label = event_name.removeprefix("EVENT_").lower()
                    self._backend.subscribe(
                        event, lambda label=label, **kwargs:
                        self._backend.record_connection_event(label, **kwargs))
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
                while not received and time.monotonic() < deadline:
                    try:
                        self._hover.check()
                    except RuntimeError as exc:
                        self._annotate_hover_abort(exc, request_id, settings, started_ns,
                                                   wait_started_ns)
                        raise
                    received = self._received.wait(min(0.1, max(0, deadline - time.monotonic())))
                try:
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
        first_ns, last_ns = metrics.get("first_ns"), metrics.get("last_ns")
        announcements = metrics.get("announcements", [])
        sizes = {item["announced_size_bytes"] for item in announcements
                 if item.get("announced_size_bytes") is not None}
        announced_size = next(iter(sizes)) if len(sizes) == 1 else None
        total = metrics.get("packets")
        notification = metrics.get("file_notification_received")
        if total is not None and total > 0:
            failure_kind = "photo_transfer_incomplete"
            message = "JPEG prenos se je zacel, vendar se datoteka do timeouta ni dokoncala."
        elif notification is True:
            failure_kind = "file_announced_without_fragments"
            message = "Tello je objavil datoteko, vendar podatkovni fragmenti niso prispeli."
        elif notification is False:
            failure_kind = "photo_request_without_data"
            message = "Po zahtevi za fotografijo ni prispela objava datoteke ali podatkovni fragment."
        else:
            failure_kind = "photo_request_without_data_state_unknown"
            message = "Zahteva je potekla brez podatkov; stanje objave datoteke ni znano."
        outgoing = metrics.get("outgoing_photo_command")
        response = metrics.get("photo_command_response")
        last_packet_ns = metrics.get("last_packet_ns")
        last_telemetry_ns = metrics.get("last_telemetry_ns")
        receiver_alive = metrics.get("receiver_thread_alive")
        connection_events = [item for item in metrics.get("connection_events") or []
                             if item.get("time_ns") is not None and item["time_ns"] >= started_ns]
        connection_events = [{**item, "seconds_from_request_start":
                              (item["time_ns"] - started_ns) / 1_000_000_000}
                             for item in connection_events]
        observations = []
        if metrics.get("telemetry_packets", 0):
            observations.append("telemetry_received_during_request")
        if metrics.get("valid_drone_packets") == 0:
            observations.append("no_valid_drone_packets_during_request")
        if receiver_alive is False:
            observations.append("receiver_thread_stopped")
        elif receiver_alive is None:
            observations.append("receiver_thread_liveness_unknown")
        if metrics.get("receiver_exception"):
            observations.append("receiver_thread_exception_observed")
        if outgoing and response is None:
            observations.append("photo_command_confirmation_not_observed_or_correlatable")
        if any(item.get("event") == "disconnected" for item in connection_events or []):
            observations.append("disconnect_event_observed")
        diagnostics = {
            "failure_kind": failure_kind, "phase": "photo_transfer", "request_id": request_id,
            "settings": settings, "elapsed_seconds": elapsed_seconds,
            "waited_seconds": waited_seconds,
            "file_notification_received": notification,
            "file_size_notifications": metrics.get("file_size_notifications"),
            "announced_file_size_bytes": announced_size, "announcements": announcements,
            "first_fragment_seconds": ((first_ns - started_ns) / 1_000_000_000
                                       if first_ns is not None else None),
            "last_fragment_seconds": ((last_ns - started_ns) / 1_000_000_000
                                      if last_ns is not None else None),
            "last_fragment_before_timeout_seconds": (
                max(0.0, elapsed_seconds - (last_ns - started_ns) / 1_000_000_000)
                if last_ns is not None else None),
            "total_fragments": total,
            "duplicate_fragments": metrics.get("duplicate_fragments", metrics.get("duplicates")),
            "unique_received_bytes": metrics.get("unique_received_bytes"),
            "missing_fragments": None, "missing_bytes": None,
            "missing_data_reason": "TelloPy ne izpostavi zanesljivega seznama manjkajocih bajtnih obmocij.",
            "previous_file_completion": metrics.get("previous_file_completion"),
            "outgoing_photo_command": ({**outgoing,
                "seconds_from_request_start": (outgoing["time_ns"] - started_ns) / 1_000_000_000}
                if outgoing else None),
            "photo_command_response": ({**response,
                "seconds_from_request_start": (response["time_ns"] - started_ns) / 1_000_000_000}
                if response else None),
            "photo_command_confirmation": (
                "correlated_packet_observed_status_unknown" if response
                else "not_observed_or_not_correlatable"),
            "received_network_packets": metrics.get("received_packets"),
            "valid_drone_packets": metrics.get("valid_drone_packets"),
            "packet_validity_meaning": "TelloPy parser accepted packet; UDP peer identity is not independently verified.",
            "last_packet_seconds": ((last_packet_ns - started_ns) / 1_000_000_000
                                     if last_packet_ns is not None else None),
            "telemetry_packets": metrics.get("telemetry_packets"),
            "last_telemetry_seconds": ((last_telemetry_ns - started_ns) / 1_000_000_000
                                        if last_telemetry_ns is not None else None),
            "receiver_thread_started": metrics.get("receiver_thread_started"),
            "receiver_thread_alive_at_timeout": receiver_alive,
            "receiver_exception": metrics.get("receiver_exception"),
            "connection_events_during_request": connection_events,
            "observations": observations,
        }
        return PhotoCaptureTimeout(message, diagnostics)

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
        try:
            backend.unsubscribe(backend.EVENT_FILE_RECEIVED, self._on_file)
        finally:
            try:
                backend.quit()
            finally:
                self._backend = None

    def __exit__(self, exc_type, exc, traceback):
        self.close()

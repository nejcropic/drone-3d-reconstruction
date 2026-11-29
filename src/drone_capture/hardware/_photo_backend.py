"""TelloPy packet observation and receiver-thread lifecycle for native JPEG capture."""

import logging
import struct
from threading import Event, Lock, current_thread
import time

from ..logging_config import _has_file_logging


class _NativeLog(logging.LoggerAdapter):
    warn = logging.LoggerAdapter.warning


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

    use_file_logging = _has_file_logging()
    if use_file_logging:
        # TelloPy shares this logger with its receiver and creates workers in __init__.
        from tellopy._internal import tello

        tello.log = _NativeLog(logging.getLogger("tellopy"), {})
    drone = PhotoBackend()
    if not use_file_logging:
        drone.set_loglevel(drone.LOG_WARN)
    return drone

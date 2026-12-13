"""Private adapter around the isolated NaturalPoint NatNet sample client."""

from collections import deque
from itertools import count
import logging
import math
import threading
import time

from ._vendor.natnet.NatNetClient import NatNetClient
from ..models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot

logger = logging.getLogger(__name__)


class OptiTrackTimeout(TimeoutError):
    def __init__(self, message, snapshot):
        super().__init__(message)
        self.snapshot = snapshot
        self.state = snapshot.state


class _NatNetAdapter:
    def __init__(self, settings, *, client_factory=NatNetClient, sessions=None):
        self.settings = dict(settings)
        self._client = client_factory()
        self._condition = threading.Condition()
        self._closed = False
        self._running = False
        self._pending_rigid_body = None
        self._latest = None
        self._generation = 0
        self._sessions = sessions if sessions is not None else count()
        self._session_generation = next(self._sessions)
        self._last_frame_number = None
        self._last_source_timestamp = None
        # Latest-only controllers never drain the recorder queue.
        self._measurements = deque(maxlen=4096)
        self._overrun = False
        self._min_clock_offset = None

    def connect(self):
        if self._running:
            raise RuntimeError("NatNet adapter je že povezan.")
        client = self._client
        try:
            client.set_server_address(self.settings["server_address"])
            client.set_client_address(self.settings["client_address"])
            client.set_use_multicast(self.settings["use_multicast"])
            client.multicast_address = self.settings["multicast_address"]
            client.command_port = self.settings["command_port"]
            client.data_port = self.settings["data_port"]
            client.set_print_level(0)
            client.rigid_body_listener = self._on_rigid_body
            client.new_frame_listener = self._on_frame
            if client.run() is False:
                raise OSError("NatNet odjemalec ni mogel odpreti UDP vtičnic.")
            self._running = True
            deadline = time.monotonic() + self.settings["connect_timeout_seconds"]
            while time.monotonic() < deadline:
                if client.connected():
                    logger.info("NatNet povezava potrjena; strežnik=%s, NatNet=%s, client=%s, transport=%s.",
                                client.get_application_name(), client.get_nat_net_version_server(),
                                client.get_server_version(),
                                "multicast" if self.settings["use_multicast"] else "unicast")
                    return
                time.sleep(min(0.02, max(0.0, deadline - time.monotonic())))
            raise TimeoutError(
                f"NatNet strežnik ni odgovoril na NAT_CONNECT v "
                f"{self.settings['connect_timeout_seconds']:g} s.")
        except BaseException:
            try:
                self.close()
            except BaseException:
                logger.exception("NatNet cleanup je odpovedal po neuspešni povezavi.")
            raise

    @staticmethod
    def _finite_values(values, expected_count, label):
        try:
            result = tuple(float(value) for value in values)
        except (TypeError, ValueError, OverflowError):
            return None, f"{label}_not_numeric"
        if len(result) != expected_count:
            return None, f"{label}_component_count_invalid"
        if not all(math.isfinite(value) for value in result):
            return None, f"{label}_not_finite"
        return result, None

    def _on_rigid_body(self, rigid_body_id, position, rotation, tracking_valid):
        if self._closed or type(rigid_body_id) is not int:
            return
        if rigid_body_id != self.settings["rigid_body_id"]:
            return
        pos, pos_error = self._finite_values(position, 3, "position")
        quat, quat_error = self._finite_values(rotation, 4, "quaternion")
        if quat is not None and not 1e-9 <= math.hypot(*quat) < math.inf:
            quat_error = "quaternion_norm_invalid"
        reported_valid = tracking_valid is True
        reason = pos_error or quat_error
        if not reported_valid:
            reason = reason or "tracking_flag_false"
        measurement_values = {
            "rigid_body_id": rigid_body_id,
            "position": pos,
            "quaternion": quat,
            "reported_tracking_valid": reported_valid,
            "tracking_valid": reason is None,
            "invalid_reason": reason,
        }
        with self._condition:
            self._pending_rigid_body = measurement_values

    def _on_frame(self, frame):
        if self._closed or not isinstance(frame, dict):
            return
        frame_number = frame.get("frame_number", frame.get("frameNumber"))
        if type(frame_number) is not int or not 0 <= frame_number <= 0xFFFFFFFF:
            with self._condition:
                self._pending_rigid_body = None
            logger.warning("Zavračam NatNet okvir brez veljavne številke.")
            return
        source_timestamp = frame.get("timestamp")
        if source_timestamp is not None:
            try:
                source_timestamp = float(source_timestamp)
            except (TypeError, ValueError, OverflowError):
                source_timestamp = None
            if source_timestamp is not None and not math.isfinite(source_timestamp):
                source_timestamp = None

        received = time.monotonic()
        with self._condition:
            if self._closed:
                return
            timestamp_reset = (
                source_timestamp is not None and self._last_source_timestamp is not None
                and source_timestamp < self._last_source_timestamp
            )
            if frame_number == self._last_frame_number and not timestamp_reset:
                self._pending_rigid_body = None
                return
            restarted = (
                (self._last_frame_number is not None and frame_number < self._last_frame_number)
                or timestamp_reset
            )
            if restarted:
                self._session_generation = next(self._sessions)
                self._min_clock_offset = None
                logger.info("NatNet okvir ali izvorni čas se je ponastavil; začel se je nov tokovni cikel %d.",
                            self._session_generation)
            self._last_frame_number = frame_number
            self._last_source_timestamp = source_timestamp
            body = self._pending_rigid_body
            self._pending_rigid_body = None
            if body is None:
                body = {
                    "rigid_body_id": self.settings["rigid_body_id"],
                    "position": None, "quaternion": None,
                    "reported_tracking_valid": False, "tracking_valid": False,
                    "invalid_reason": "rigid_body_not_present_in_frame",
                }
            pos = body["position"]
            quat = body["quaternion"]
            if source_timestamp is not None:
                # Different clock origins: only excess delay above the best observed offset is known.
                offset = received - source_timestamp
                if self._min_clock_offset is None or offset < self._min_clock_offset:
                    self._min_clock_offset = offset
                if body["tracking_valid"] and offset - self._min_clock_offset > self.settings["stale_after_seconds"]:
                    body["tracking_valid"] = False
                    body["invalid_reason"] = "source_timestamp_delayed"
            measurement = OptiTrackMeasurement(
                rigid_body_id=body["rigid_body_id"], frame_number=frame_number,
                x_m=pos[0] if pos else None, y_m=pos[1] if pos else None,
                z_m=pos[2] if pos else None,
                qx=quat[0] if quat else None, qy=quat[1] if quat else None,
                qz=quat[2] if quat else None, qw=quat[3] if quat else None,
                tracking_valid=body["tracking_valid"],
                reported_tracking_valid=body["reported_tracking_valid"],
                source_timestamp_seconds=source_timestamp,
                received_monotonic_seconds=received,
                session_generation=self._session_generation,
                invalid_reason=body["invalid_reason"],
            )
            self._generation += 1
            self._latest = measurement
            if len(self._measurements) == self._measurements.maxlen:
                self._overrun = True
            self._measurements.append((measurement, self._generation))
            self._condition.notify_all()

    def _snapshot_for(self, measurement, generation):
        age = max(0.0, time.monotonic() - measurement.received_monotonic_seconds)
        if age > self.settings["stale_after_seconds"]:
            state = OptiTrackSampleState.STALE
        elif not measurement.tracking_valid:
            state = OptiTrackSampleState.TRACKING_INVALID
        else:
            state = OptiTrackSampleState.VALID
        return OptiTrackSnapshot(state, measurement, age, generation)

    def latest_measurement(self):
        with self._condition:
            return self._latest

    def latest_snapshot(self):
        with self._condition:
            measurement, generation = self._latest, self._generation
        if measurement is None:
            return OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, generation)
        return self._snapshot_for(measurement, generation)

    def wait_for_new_measurement(self, timeout):
        if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("NatNet timeout mora biti pozitivno končno število.")
        if not self._running:
            raise RuntimeError("Najprej poveži OptiTrackDriver.")
        deadline = time.monotonic() + timeout
        with self._condition:
            while not self._measurements and not self._closed:
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    snapshot = self.latest_snapshot()
                    raise OptiTrackTimeout(
                        f"V {timeout:g} s ni prispel nov NatNet okvir (stanje={snapshot.state.value}).",
                        snapshot,
                    )
                self._condition.wait(remaining)
            if self._closed:
                raise RuntimeError("OptiTrack povezava je zaprta.")
            if self._overrun:
                self._overrun = False
                raise BufferError("OptiTrack je presegel medpomnilnik snemanja. Najstarejše meritve so izgubljene.")
            measurement, generation = self._measurements.popleft()
        return self._snapshot_for(measurement, generation)

    def metadata(self):
        client = self._client
        return {
            "client_source": "NaturalPoint NatNet Python sample (isolated project fork)",
            "natnet_server_name": client.get_application_name(),
            "natnet_server_version": client.get_server_version(),
            "natnet_protocol_version": client.get_nat_net_version_server(),
            "coordinate_system": "Motive source axes; untransformed",
            "position_units": "metres",
            "quaternion_order": "qx,qy,qz,qw",
            "timestamp_semantics": "NatNet frame timestamp; not an image exposure timestamp",
            "settings": dict(self.settings),
        }

    def close(self):
        with self._condition:
            if self._closed:
                return
            self._closed = True
            self._condition.notify_all()
        try:
            self._client.rigid_body_listener = None
            self._client.new_frame_listener = None
            self._client.shutdown()
        finally:
            self._running = False


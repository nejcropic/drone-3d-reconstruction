"""Public passive OptiTrack pose receiver; no Tello or flight functionality."""

import ipaddress
import logging
import math

from ..models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
from ._natnet import OptiTrackTimeout, _NatNetAdapter

logger = logging.getLogger(__name__)


def _validate_settings(settings):
    for name in ("server_address", "client_address", "multicast_address"):
        if not isinstance(settings[name], str):
            raise ValueError(f"{name} mora biti IPv4 niz.")
        try:
            address = ipaddress.ip_address(settings[name])
        except ValueError as exc:
            raise ValueError(f"{name} mora biti veljaven IPv4 naslov.") from exc
        if address.version != 4:
            raise ValueError(f"{name} mora biti veljaven IPv4 naslov.")
    if not ipaddress.ip_address(settings["multicast_address"]).is_multicast:
        raise ValueError("multicast_address mora biti multicast IPv4 naslov.")
    if type(settings["use_multicast"]) is not bool:
        raise ValueError("use_multicast mora biti bool.")
    for name in ("command_port", "data_port"):
        value = settings[name]
        if type(value) is not int or not 1 <= value <= 65535:
            raise ValueError(f"{name} mora biti celo število 1..65535.")
    if settings["command_port"] == settings["data_port"]:
        raise ValueError("command_port in data_port morata biti različna.")
    rigid_body_id = settings["rigid_body_id"]
    if type(rigid_body_id) is not int or not 0 <= rigid_body_id <= 0xFFFFFFFF:
        raise ValueError("rigid_body_id mora biti celo število 0..4294967295.")
    for name in ("connect_timeout_seconds", "stale_after_seconds"):
        value = settings[name]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} mora biti pozitivno končno število.")
    return settings


class OptiTrackDriver:
    """Receive raw Motive rigid-body measurements over NatNet.

    Construction is offline. ``connect()`` starts the private NatNet client;
    pose axes and the xyzw quaternion are passed through without Tello mapping.
    """

    def __init__(self, server_address="127.0.0.1", client_address="127.0.0.1",
                 command_port=1510, data_port=1511, multicast_address="239.255.42.99",
                 use_multicast=False, rigid_body_id=1, connect_timeout_seconds=5.0,
                 stale_after_seconds=0.1, *, _adapter_factory=_NatNetAdapter):
        self._settings = _validate_settings({
            "server_address": server_address,
            "client_address": client_address,
            "command_port": command_port,
            "data_port": data_port,
            "multicast_address": multicast_address,
            "use_multicast": use_multicast,
            "rigid_body_id": rigid_body_id,
            "connect_timeout_seconds": connect_timeout_seconds,
            "stale_after_seconds": stale_after_seconds,
        })
        self._adapter_factory = _adapter_factory
        self._adapter = None

    def connect(self):
        if self._adapter is not None:
            raise RuntimeError("OptiTrackDriver je že povezan.")
        adapter = self._adapter_factory(self._settings)
        self._adapter = adapter
        try:
            adapter.connect()
        except BaseException:
            try:
                adapter.close()
            except Exception:
                logger.exception("NatNet cleanup je odpovedal po neuspešni povezavi.")
            self._adapter = None
            raise
        logger.info("OptiTrack/NatNet sprejem je pripravljen za rigid body ID %d.",
                    self._settings["rigid_body_id"])
        return self

    def close(self):
        adapter, self._adapter = self._adapter, None
        if adapter is not None:
            adapter.close()

    def __enter__(self):
        return self.connect()

    def __exit__(self, exc_type, exc, traceback):
        try:
            self.close()
        except Exception:
            if exc is None:
                raise
            logger.exception("OptiTrack cleanup je odpovedal ob prvotni napaki.")
        return False

    @property
    def latest_measurement(self) -> OptiTrackMeasurement | None:
        if self._adapter is None:
            return None
        return self._adapter.latest_measurement()

    @property
    def latest_status(self) -> OptiTrackSnapshot:
        if self._adapter is None:
            return OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 0)
        return self._adapter.latest_snapshot()

    def wait_for_new_measurement(self, timeout=None) -> OptiTrackSnapshot:
        if self._adapter is None:
            raise RuntimeError("Najprej poveži OptiTrackDriver.")
        timeout = self._settings["connect_timeout_seconds"] if timeout is None else timeout
        return self._adapter.wait_for_new_measurement(timeout)

    @property
    def session_metadata(self) -> dict:
        if self._adapter is None:
            return {"settings": dict(self._settings)}
        return self._adapter.metadata()


__all__ = ["OptiTrackDriver", "OptiTrackMeasurement", "OptiTrackSampleState",
           "OptiTrackSnapshot", "OptiTrackTimeout"]

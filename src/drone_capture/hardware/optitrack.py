"""Public passive OptiTrack pose receiver; no Tello or flight functionality."""

from functools import partial
from itertools import count
import logging

from ..models import OptiTrackMeasurement, OptiTrackSampleState, OptiTrackSnapshot
from ..validation import validate_optitrack_settings
from ._natnet import OptiTrackTimeout, _NatNetAdapter

logger = logging.getLogger(__name__)


class OptiTrackDriver:
    """Receive raw Motive rigid-body measurements over NatNet.

    Construction is offline. One lifecycle owner should call ``connect()``,
    ``reconnect()``, and ``close()``. ``connect()`` starts the private NatNet
    client; pose axes and the xyzw quaternion pass through without Tello mapping.
    """

    def __init__(self, server_address="127.0.0.1", client_address="127.0.0.1",
                 command_port=1510, data_port=1511, multicast_address="239.255.42.99",
                 use_multicast=False, rigid_body_id=1, connect_timeout_seconds=5.0,
                 stale_after_seconds=0.1, *, _adapter_factory=None):
        self._settings = {
            "server_address": server_address,
            "client_address": client_address,
            "command_port": command_port,
            "data_port": data_port,
            "multicast_address": multicast_address,
            "use_multicast": use_multicast,
            "rigid_body_id": rigid_body_id,
            "connect_timeout_seconds": connect_timeout_seconds,
            "stale_after_seconds": stale_after_seconds,
        }
        validate_optitrack_settings(self._settings)
        # Share the stream counter across reconnects and source resets.
        self._adapter_factory = _adapter_factory or partial(_NatNetAdapter, sessions=count())
        self._adapter = None

    def connect(self):
        if self._adapter is not None:
            raise RuntimeError("OptiTrackDriver je že povezan.")
        adapter = self._adapter_factory(self._settings)
        adapter.connect()
        self._adapter = adapter
        logger.info("OptiTrack/NatNet sprejem je pripravljen za rigid body ID %d.",
                    self._settings["rigid_body_id"])
        return self

    def close(self):
        adapter, self._adapter = self._adapter, None
        if adapter is not None:
            adapter.close()

    def reconnect(self):
        """Replace the NatNet session; this may block and belongs outside control loops."""
        self.close()
        return self.connect()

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
        adapter = self._adapter
        if adapter is None:
            return None
        measurement = adapter.latest_measurement()
        return measurement if adapter is self._adapter else None

    @property
    def latest_status(self) -> OptiTrackSnapshot:
        adapter = self._adapter
        if adapter is None:
            return OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 0)
        snapshot = adapter.latest_snapshot()
        if adapter is not self._adapter:
            return OptiTrackSnapshot(OptiTrackSampleState.NO_DATA, None, None, 0)
        return snapshot

    def wait_for_new_measurement(self, timeout=None) -> OptiTrackSnapshot:
        adapter = self._adapter
        if adapter is None:
            raise RuntimeError("Najprej poveži OptiTrackDriver.")
        timeout = self._settings["connect_timeout_seconds"] if timeout is None else timeout
        snapshot = adapter.wait_for_new_measurement(timeout)
        if adapter is not self._adapter:
            raise RuntimeError("OptiTrack povezava se je med čakanjem zaprla.")
        return snapshot

    @property
    def session_metadata(self) -> dict:
        adapter = self._adapter
        if adapter is None:
            return {"settings": dict(self._settings)}
        return adapter.metadata()


__all__ = ["OptiTrackDriver", "OptiTrackMeasurement", "OptiTrackSampleState",
           "OptiTrackSnapshot", "OptiTrackTimeout"]

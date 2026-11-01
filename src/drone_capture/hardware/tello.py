"""The single public Tello API. Protocol adapters remain implementation details.

Connections open on first use. Each session uses one protocol: SDK or native
photos. Changing protocols requires closing the session and restarting Tello.
"""

from contextlib import contextmanager

from ..models import RC
from ..validation import validate_duration
from ._photo import Photo, _PhotoDriver
from ._photo_errors import PhotoCaptureTimeout, PhotoConnectionTimeout
from ._sdk import _SdkDriver

__all__ = ["TelloDriver", "RC", "Photo", "PhotoCaptureTimeout", "PhotoConnectionTimeout",
           "validate_duration"]


class TelloDriver:
    def __init__(self, host="192.168.10.1", min_battery=50, rc_limit=20, *,
                 camera_quality=1, photo_quality="high", wait_for_state=True):
        self._sdk = _SdkDriver(host=host, min_battery=min_battery, rc_limit=rc_limit,
                               camera_quality=camera_quality, wait_for_state=wait_for_state)
        self._photo = _PhotoDriver(host=host, photo_quality=photo_quality)
        self._opened = False
        self._current = None
        self._active_operation = None

    @property
    def photo_quality(self):
        return self._photo.photo_quality

    def __enter__(self):
        if self._opened:
            raise RuntimeError("Gonilnik je že odprt.")
        self._opened = True
        return self

    def __exit__(self, exc_type, exc, traceback):
        self.close()

    def _use(self, adapter):
        if not self._opened:
            raise RuntimeError("Povezava ni odprta; uporabi 'with TelloDriver()'.")
        if self._current is adapter:
            return adapter
        if self._active_operation or self._sdk._may_be_flying:
            raise RuntimeError("Med letom ali videoprikazom ne moreš preklopiti protokola za fotografije.")
        if self._current is not None:
            raise RuntimeError(
                "Menjava SDK/native protokola v isti seji ni podprta. Zaključi sejo, "
                "izklopi/vklopi Tello in nato zaženi primer za drugi protokol."
            )
        adapter.__enter__()
        self._current = adapter
        return adapter

    def status(self) -> dict:
        return self._use(self._sdk).status()

    def check_rc(self, command: RC) -> None:
        self._sdk.check_rc(command)

    def set_camera_quality(self, quality: int) -> bool:
        if self._active_operation:
            raise RuntimeError("Kakovost videotoka nastavi pred začetkom prikaza ali leta.")
        return self._use(self._sdk).set_camera_quality(quality)

    def set_photo_quality(self, quality: str) -> None:
        self._use(self._photo).set_photo_quality(quality)

    def take_photo(self, timeout=30.0) -> Photo:
        return self._use(self._photo).take_photo(timeout=timeout)

    @contextmanager
    def camera(self):
        if self._active_operation:
            raise RuntimeError("Let ali videoprikaz je že aktiven.")
        adapter = self._use(self._sdk)
        self._active_operation = "camera"
        try:
            with adapter.camera() as reader:
                yield reader
        finally:
            self._active_operation = None

    @contextmanager
    def flight(self):
        if self._active_operation:
            raise RuntimeError("Let ali videoprikaz je že aktiven.")
        adapter = self._use(self._sdk)
        self._active_operation = "flight"
        try:
            with adapter.flight():
                yield self
        finally:
            self._active_operation = None

    def pulse(self, command: RC, seconds: float) -> None:
        if self._active_operation != "flight":
            raise RuntimeError("RC je dovoljen samo v aktivnem flight() bloku.")
        self._sdk.pulse(command, seconds)

    def land(self) -> None:
        self._use(self._sdk).land()

    def close(self) -> None:
        try:
            if self._current is not None:
                self._current.close()
        finally:
            self._current = None
            self._opened = False
            self._active_operation = None

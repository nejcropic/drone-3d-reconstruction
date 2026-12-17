"""The single public Tello API. Protocol adapters remain implementation details.

Connections open on first use. Each session uses one protocol: SDK or native
photos. Changing protocols requires closing the session and restarting Tello.
"""

from contextlib import ExitStack, contextmanager
import logging
import math
import time

from ..models import RC
from ..validation import validate_duration
from ._photo import Photo, _PhotoDriver
from ._photo_errors import PhotoCaptureTimeout, PhotoConnectionTimeout
from ._sdk import _SdkDriver, _cleanup_after, _run_cleanup

__all__ = ["TelloDriver", "RC", "Photo", "PhotoCaptureTimeout", "PhotoConnectionTimeout",
           "validate_duration"]

logger = logging.getLogger(__name__)


class TelloDriver:
    def __init__(self, host="192.168.10.1", min_battery=50, rc_limit=20, *,
                 camera_quality=1, photo_quality="high", wait_for_state=True):
        self._sdk = _SdkDriver(host=host, min_battery=min_battery, rc_limit=rc_limit,
                               camera_quality=camera_quality, wait_for_state=wait_for_state)
        self._photo = _PhotoDriver(host=host, photo_quality=photo_quality)
        self._opened = False
        self._selected = None
        self._current = None
        self._active_operation = None
        self._pending_video = None

    @property
    def photo_quality(self):
        return self._photo.photo_quality

    def __enter__(self):
        if self._opened:
            raise RuntimeError("Gonilnik je že odprt.")
        self._opened = True
        return self

    def __exit__(self, exc_type, exc, traceback):
        if self._active_operation == "native_landing_unconfirmed":
            if exc is not None:
                try:
                    exc.preserve_drone_wifi = True
                except Exception:
                    pass
                logger.error("PRISTANEK NI POTRJEN: native povezavo in Wi-Fi ohranjam; "
                             "operater mora dron fizično preveriti in poklicati "
                             "confirm_native_landed().")
                return False
            error = RuntimeError(
                "Native pristanek ni potrjen; cleanup/Wi-Fi sta zadrzana. "
                "Po fizicni potrditvi poklici confirm_native_landed().")
            error.preserve_drone_wifi = True
            raise error
        _run_cleanup(self.close, exc)

    def _use(self, adapter):
        if not self._opened:
            raise RuntimeError("Povezava ni odprta; uporabi 'with TelloDriver()'.")
        if self._current is adapter:
            return adapter
        if self._active_operation or self._sdk._may_be_flying:
            raise RuntimeError("Med letom ali videoprikazom ne moreš preklopiti protokola za fotografije.")
        if self._selected is not None and self._selected is not adapter:
            raise RuntimeError(
                "Menjava SDK/native protokola v isti seji ni podprta. Zaključi sejo, "
                "izklopi/vklopi Tello in nato zaženi primer za drugi protokol."
            )
        self._selected = adapter
        adapter.__enter__()
        self._current = adapter
        return adapter

    def status(self) -> dict:
        return self._use(self._sdk).status()

    def telemetry_status(self, *, max_age_seconds=0.35):
        """Inspect cached SDK telemetry without opening a connection."""
        if self._current is not self._sdk:
            raise RuntimeError("An open SDK connection is required.")
        return self._sdk.telemetry_status(max_age_seconds=max_age_seconds)

    def reconnect(self, *, max_attempts=3, timeout_seconds=5.0) -> dict:
        """Recover the existing SDK session outside active flight/camera operations."""
        if self._current is not self._sdk:
            raise RuntimeError("Reconnect requires the already selected SDK transport.")
        if self._active_operation not in (None, "sdk_landing_unconfirmed"):
            raise RuntimeError("Reconnect is not allowed during an active operation.")
        return self._sdk.reconnect(max_attempts=max_attempts, timeout_seconds=timeout_seconds)

    def check_rc(self, command: RC) -> None:
        self._sdk.check_rc(command)

    def set_camera_quality(self, quality: int) -> bool:
        if self._active_operation:
            raise RuntimeError("Kakovost videotoka nastavi pred začetkom prikaza ali leta.")
        return self._use(self._sdk).set_camera_quality(quality)

    def set_photo_quality(self, quality: str) -> None:
        self._use(self._photo).set_photo_quality(quality)

    def take_photo(self, timeout=30.0) -> Photo:
        if self._active_operation == "laboratory_hover":
            raise RuntimeError("Laboratorijski test pristanka ne dovoljuje fotografiranja.")
        return self._use(self._photo).take_photo(timeout=timeout)

    def photo_preflight_snapshot(self, *, timeout=5.0) -> dict:
        """Collect native flight telemetry without takeoff, landing, or photo-quality changes."""
        if self._active_operation:
            raise RuntimeError("Med letom ali zajemom ni mogoce vzeti preflight snapshot.")
        if not math.isfinite(timeout) or not 0 < timeout <= 10:
            raise ValueError("Preflight timeout mora biti med 0 in 10 s.")
        adapter = self._photo
        if self._current is None:
            adapter._skip_initial_quality_on_open = True
        try:
            self._use(adapter)
        finally:
            adapter._skip_initial_quality_on_open = False
        return adapter.preflight_snapshot(self._sdk.min_battery, timeout=timeout)

    @contextmanager
    def _operation(self, adapter, name):
        if self._active_operation or self.sdk_landing_pending:
            raise RuntimeError("Let ali videoprikaz je že aktiven.")
        self._use(adapter)
        self._active_operation = name
        try:
            yield adapter
        finally:
            if (adapter is self._photo
                    and getattr(adapter._hover, "landing_unconfirmed", False) is True):
                self._active_operation = "native_landing_unconfirmed"
            elif adapter is self._sdk and adapter.landing_pending is True:
                self._active_operation = "sdk_landing_unconfirmed"
            else:
                self._active_operation = None

    @contextmanager
    def camera(self):
        with self._operation(self._sdk, "camera") as adapter, adapter.camera() as reader:
            yield reader

    @contextmanager
    def video_flight(self, *, before_takeoff=None, prepare_video=None, on_frame=None,
                     during_takeoff=None, require_landing_confirmation=False):
        """Yield a passive sampler. The calling thread retains all SDK commands.

        Optional during_takeoff follows flight() semantics on the owner thread.
        It may supervise the reply wait but must not dispatch motion commands.
        """
        from ..capture.video_sync import VideoFrameSampler

        with self._operation(self._sdk, "video") as adapter:
            video = ExitStack()
            with _cleanup_after(video.close):
                reader = video.enter_context(adapter.camera())
                sampler = VideoFrameSampler(reader, on_frame=on_frame).start()
                video.callback(sampler.wait)
                try:
                    if prepare_video is not None:
                        prepare_video(sampler)
                    options = dict(before_takeoff=before_takeoff,
                                   require_landing_confirmation=require_landing_confirmation)
                    if during_takeoff is not None:
                        options["during_takeoff"] = during_takeoff
                    with adapter.flight(**options):
                        self._active_operation = "flight"
                        yield sampler
                finally:
                    # LAND runs first. Keep even streamoff out of operator recovery.
                    sampler.stop()
                    if self.sdk_landing_pending:
                        self._pending_video = video.pop_all()

    @contextmanager
    def flight(self, *, before_takeoff=None, during_takeoff=None, require_landing_confirmation=False):
        """Check preflight after the battery query and supervise the SDK reply wait.

        during_takeoff runs on the owner thread. Read cached telemetry only,
        raise to abort into LAND, or request an explicit operator emergency.
        With require_landing_confirmation, handle sdk_landing_pending even
        after normal exit, inside the driver and Wi-Fi contexts.
        """
        with self._operation(self._sdk, "flight") as adapter:
            if before_takeoff is None and during_takeoff is None and not require_landing_confirmation:
                context = adapter.flight()
            else:
                context = adapter.flight(before_takeoff=before_takeoff, during_takeoff=during_takeoff,
                                         require_landing_confirmation=require_landing_confirmation)
            with context:
                yield self

    @contextmanager
    def photo_hover(self, *, ground_confirmed=False, max_seconds=90, telemetry_timeout=3):
        """Experimental native hover + JPEG capture; no movement control."""
        if (not math.isfinite(max_seconds) or not 10 <= max_seconds <= 120
                or not math.isfinite(telemetry_timeout) or not 0.5 <= telemetry_timeout <= 5):
            raise ValueError("photo_hover zahteva 10..120 s leta in 0.5..5 s telemetrijskega timeouta.")
        with self._operation(self._photo, "photo_hover") as adapter, adapter.hover_for_photos(
            self._sdk.min_battery, max_seconds=max_seconds, telemetry_timeout=telemetry_timeout,
            ground_confirmed=ground_confirmed,
        ):
            yield self

    @property
    def native_landing_pending(self):
        return self._active_operation == "native_landing_unconfirmed"

    @contextmanager
    def laboratory_hover(self, *, ground_confirmed=False):
        """Dedicated guarded 2-second hover/landing validation; no photos or RC.

        Only for a secured laboratory with independent physical recovery.
        Always requires physical landing confirmation before connection cleanup.
        """
        if ground_confirmed is not True:
            raise ValueError("Operater mora potrditi tla, mirujoče motorje in zavarovan prostor.")
        with self._operation(self._photo, "laboratory_hover") as adapter, adapter.hover_for_photos(
            self._sdk.min_battery, max_seconds=20, telemetry_timeout=2, ground_confirmed=True,
            laboratory_landing_retries=True,
        ):
            # Guard checks remain active while main thread waits.
            deadline = time.monotonic() + 2
            while time.monotonic() < deadline:
                adapter._hover.check()
                time.sleep(0.05)
            yield

    def native_landing_report(self):
        if self._photo._hover is None:
            raise RuntimeError("Native nadzor leta ni odprt.")
        return self._photo._hover.laboratory_report()

    def retry_native_land(self):
        """Operator-requested LAND in retained native session; never takeoff/emergency."""
        if not self.native_landing_pending:
            raise RuntimeError("Ni nepotrjenega native pristanka.")
        return self._photo._hover.request_land_again()

    def confirm_native_landed(self) -> None:
        """Authorize cleanup after the operator physically confirms the drone is landed."""
        if self._active_operation != "native_landing_unconfirmed":
            raise RuntimeError("Ni native pristanka, ki caka na potrditev operaterja.")
        self._photo.confirm_hover_landed()
        self._active_operation = None

    def pulse(self, command: RC, seconds: float) -> None:
        self._require_sdk_flight()
        self._sdk.pulse(command, seconds)

    def rc_sequence(self, commands: list[RC] | tuple[RC, ...]) -> None:
        """Dispatch 1–200 prepared body-frame samples at 20 Hz, then attempt RC=0.

        Raises TimeoutError if a sample's scheduled time is missed by 25 ms or more.
        """
        self._require_sdk_flight()
        self._sdk.rc_sequence(commands)

    def rc_feedback(self, sample, *, on_dispatch=None, on_dispatch_timed=None, flight_deadline=None,
                    max_lateness_s=None) -> None:
        """Sample fresh RC at 20 Hz until None or 200 ticks by default.

        An explicit absolute monotonic flight_deadline replaces the short test
        count, preserving per-tick deadlines and the driver's command bounds.

        Both sample() and optional on_dispatch(command, status) run synchronously.
        Optional on_dispatch_timed(command, status, started, completed) records
        actual SDK feedback calls using the host monotonic clock, not cleanup calls.
        A completed send is not a drone acknowledgement. Attempt RC=0 on exit
        only while flight control is still active and permitted.
        With a flight_deadline, max_lateness_s may relax the half-period slot
        tolerance for long flights; a later slot still stops the loop.
        """
        self._require_sdk_flight()
        if flight_deadline is not None:
            self._sdk.rc_feedback(sample, on_dispatch=on_dispatch, on_dispatch_timed=on_dispatch_timed,
                                  flight_deadline=flight_deadline, max_lateness_s=max_lateness_s)
        elif on_dispatch_timed is None:
            self._sdk.rc_feedback(sample, on_dispatch=on_dispatch)
        else:
            self._sdk.rc_feedback(sample, on_dispatch=on_dispatch, on_dispatch_timed=on_dispatch_timed)

    def _require_sdk_flight(self) -> None:
        if self._active_operation != "flight":
            raise RuntimeError("RC je dovoljen samo v aktivnem flight() bloku.")

    @property
    def sdk_landing_pending(self) -> bool:
        return self._current is self._sdk and self._sdk.landing_pending is True

    def emergency_stop(self) -> None:
        """Manual motor cutoff, only on the already selected SDK transport."""
        if self._current is not self._sdk:
            raise RuntimeError("EMERGENCY zahteva že odprto SDK povezavo.")
        self._sdk.emergency_stop()

    def confirm_sdk_landed(self) -> None:
        """Call only after physically checking the drone and stopped motors."""
        if not self.sdk_landing_pending or self._active_operation == "flight":
            raise RuntimeError("Ni zaključenega SDK leta, ki čaka na potrditev.")
        self._sdk.confirm_landed()
        self._active_operation = None
        if self._pending_video is not None:
            video, self._pending_video = self._pending_video, None
            video.close()

    def land(self) -> None:
        if self._active_operation in ("photo_hover", "laboratory_hover", "native_landing_unconfirmed"):
            self._photo._hover.land()
        else:
            self._use(self._sdk).land()

    def close(self) -> None:
        if self._current is self._sdk:
            self._sdk._ready()  # Reject a foreign thread before detaching the session.
        if self._active_operation == "native_landing_unconfirmed":
            error = RuntimeError(
                "Native povezava ostane odprta: pristanek ni potrjen. "
                "Po fizicni potrditvi poklici confirm_native_landed().")
            error.preserve_drone_wifi = True
            raise error
        if self._active_operation in ("photo_hover", "laboratory_hover") and self._photo._hover is not None:
            try:
                self._photo._hover.land()
            except BaseException as exc:
                if getattr(self._photo._hover, "landing_unconfirmed", False) is True:
                    self._active_operation = "native_landing_unconfirmed"
                    try:
                        exc.preserve_drone_wifi = True
                    except Exception:
                        pass
                raise
            if getattr(self._photo._hover, "landing_unconfirmed", False) is True:
                self._active_operation = "native_landing_unconfirmed"
                error = RuntimeError("Native pristanek ni potrjen; povezava ostaja odprta.")
                error.preserve_drone_wifi = True
                raise error
        try:
            if self._current is not None:
                self._current.close()
        finally:
            if self.sdk_landing_pending:
                self._active_operation = "sdk_landing_unconfirmed"
            else:
                self._selected = None
                self._current = None
                self._opened = False
                self._active_operation = None

"""Experimental native Tello takeoff/photo/landing supervision.

This adapter only sends takeoff and land. It has no movement or emergency path.
"""

from contextlib import contextmanager
import logging
from threading import Event, Lock, Thread
import json
import math
import struct
import time

logger = logging.getLogger(__name__)


def _decode_native_flight_ints(payload):
    """Decode native FlightData words, bypassing TelloPy's faulty int16 helper."""
    if len(payload) < 17:
        return None
    signed = lambda offset: struct.unpack_from("<h", payload, offset)[0]
    unsigned = lambda offset: struct.unpack_from("<H", payload, offset)[0]
    return {
        "height": signed(0),
        "north_speed": signed(2),
        "east_speed": signed(4),
        "ground_speed": signed(6),
        "fly_time": unsigned(8),
        "drone_battery_left": unsigned(13),
        "drone_fly_time_left": unsigned(15),
    }


def _ground_telemetry_conflicts(fields):
    conflicts = []
    if fields.get("em_sky") != 0:
        conflicts.append("em_sky_not_zero_or_unknown")
    height = fields.get("height")
    if type(height) is not int:
        conflicts.append("height_unavailable")
    elif height > 0:
        conflicts.append("positive_height")
    return conflicts


class _NativeHover:
    PREFLIGHT_TIMEOUT = 5.0
    TAKEOFF_TIMEOUT = 10.0
    SETTLE_SECONDS = 2.0
    LAND_TIMEOUT = 12.0
    POLL_SECONDS = 0.05
    GROUND_SAMPLES = 3

    def __init__(self, backend, min_battery, *, ground_confirmed=False,
                 max_seconds=90, telemetry_timeout=3):
        if type(min_battery) is not int or not 1 <= min_battery <= 100:
            raise ValueError("Meja baterije mora biti celo stevilo od 1 do 100.")
        if not math.isfinite(max_seconds) or not 0 < max_seconds <= 120:
            raise ValueError("Native hover omejitev mora biti vec kot 0 in najvec 120 s.")
        if not math.isfinite(telemetry_timeout) or not 0 < telemetry_timeout <= 5:
            raise ValueError("Telemetrijski timeout mora biti vec kot 0 in najvec 5 s.")
        self.backend = backend
        self.min_battery = min_battery
        self.ground_confirmed = ground_confirmed is True
        self.max_seconds = max_seconds
        self.telemetry_timeout = telemetry_timeout
        self._lock = Lock()
        self._land_lock = Lock()
        self._updated = Event()
        self._stop = Event()
        self._land_finished = Event()
        self._fault = None
        self._last = None
        self._generation = 0
        self._data = None
        self._takeoff_attempted = False
        self._landing_confirmed = False
        self._landing_error = None
        self._landing_send_result = None
        self._landing_diagnostics = None
        self._operator_landed_confirmed = False
        self._land_command_time = None
        self._land_armed = False
        self._post_land_telemetry_samples = 0
        self._started = None
        self._thread = None
        self._subscribed = False
        self._laboratory_landing_retries = False
        self._telemetry_history = []
        self._telemetry_callback = self._telemetry

    @property
    def landing_unconfirmed(self):
        return self._takeoff_attempted and not self._operator_landed_confirmed

    def confirm_operator_landed(self):
        """Permit local cleanup only after the operator physically sees landing."""
        if not self.landing_unconfirmed or self._landing_error is None:
            raise RuntimeError("Pristanek ne caka na operaterjevo potrditev.")
        if self._subscribed:
            self.backend.unsubscribe(self.backend.EVENT_FLIGHT_DATA, self._telemetry_callback)
            self._subscribed = False
        self._operator_landed_confirmed = True

    def _telemetry(self, event=None, sender=None, data=None, **kwargs):
        if sender is not self.backend or data is None:
            return
        # TelloPy 0.7.0's int16 helper mishandles any nonzero high byte. Prefer
        # corrected words captured from the same native packet by our adapter.
        fields = (
            "battery_percentage", "battery_low", "battery_lower", "height",
            "north_speed", "east_speed", "ground_speed", "fly_time",
            "imu_state", "pressure_state", "down_visual_state", "power_state",
            "battery_state", "gravity_state", "wind_state", "imu_calibration_state",
            "drone_battery_left", "drone_fly_time_left", "em_sky", "em_ground",
            "em_open", "drone_hover", "outage_recording", "factory_mode",
            "fly_mode", "throw_fly_timer", "camera_state", "electrical_machinery_state",
            "front_in", "front_out", "front_lsc", "temperature_height", "wifi_strength",
        )
        values = {name: getattr(data, name, None) for name in fields}
        values["integer_decode_source"] = "TelloPy"
        raw_source = getattr(self.backend, "get_last_flight_payload", None)
        if callable(raw_source):
            raw_sample = raw_source()
            if raw_sample is not None and raw_sample[0] == getattr(data, "recv_time", None):
                corrected = _decode_native_flight_ints(raw_sample[1])
                if corrected is not None:
                    values.update(corrected)
                    values["integer_decode_source"] = "project_adapter_raw_packet"
        values["recv_time"] = getattr(data, "recv_time", None)
        values["event_time"] = getattr(data, "event_time", None)
        with self._lock:
            self._data = values
            self._last = time.monotonic()
            self._generation += 1
            self._telemetry_history.append({"monotonic": self._last, "fields": dict(values)})
            self._telemetry_history = self._telemetry_history[-2000:]
            if self._land_armed:
                self._post_land_telemetry_samples += 1
        self._updated.set()

    def _snapshot(self):
        with self._lock:
            return self._last, self._generation, dict(self._data or {})

    def _preflight_report(self):
        stamp, generation, data = self._snapshot()
        age = time.monotonic() - stamp if stamp is not None else None
        battery = data.get("battery_percentage")
        battery_valid = type(battery) is int and 0 <= battery <= 100
        battery_safe = (battery_valid and battery >= self.min_battery
                        and not data.get("battery_low") and not data.get("battery_lower"))
        fresh = age is not None and age <= self.telemetry_timeout
        return {
            "sample_received": stamp is not None,
            "sample_age_seconds": age,
            "sample_received_monotonic": stamp,
            "telemetry_generation": generation,
            "fields": data if stamp is not None else None,
            "field_interpretation": {
                "battery_percentage": "integer percent, as decoded by TelloPy",
                "height": "signed little-endian int16; SMerrony/tello says likely decimetres, TelloLib leaves unit unspecified",
                "em_ground": "bit 1; TelloLib and SMerrony/tello label it on-ground, but this sample reports 0 while user confirms grounded",
                "em_sky": "bit 0; TelloLib and SMerrony/tello label it flying",
                "electrical_machinery_state": "raw byte; enum meaning undocumented",
            },
            "telemetry_fresh": fresh,
            "battery_valid": battery_valid,
            "battery_safe_for_configured_limit": battery_safe,
            "minimum_battery_percent": self.min_battery,
            "ground_state_semantics_confirmed_by_sensor": False,
            "ground_confirmed_by_operator": self.ground_confirmed,
            "ground_telemetry_conflicts": (
                _ground_telemetry_conflicts(data) if stamp is not None
                else ["flight_data_unavailable"]
            ),
            "takeoff_allowed": False,
            "reason": None,
        }

    def snapshot_preflight(self, timeout=5.0):
        """Passively sample native flight data; never sends takeoff or land."""
        if not math.isfinite(timeout) or not 0 < timeout <= 10:
            raise ValueError("Preflight timeout mora biti med 0 in 10 s.")
        if self._subscribed:
            raise RuntimeError("Native telemetrijski snapshot je ze aktiven.")
        event = self.backend.EVENT_FLIGHT_DATA
        self.backend.subscribe(event, self._telemetry_callback)
        self._subscribed = True
        try:
            received = self._updated.wait(timeout)
            report = self._preflight_report()
            if not received:
                report["reason"] = "V casovni omejitvi ni prispela telemetrija."
            elif not report["telemetry_fresh"]:
                report["reason"] = "Zadnji vzorec je ob pregledu ze zastarel."
            elif not report["battery_safe_for_configured_limit"]:
                report["reason"] = "Baterija je neveljavna, pod nastavljeno mejo ali z opozorilom."
            else:
                report["reason"] = "Snapshot je pasiven; vzlet ni bil zahtevan."
            return report
        finally:
            self.backend.unsubscribe(event, self._telemetry_callback)
            self._subscribed = False

    def _reason(self):
        last, _, data = self._snapshot()
        now = time.monotonic()
        if last is None or now - last > self.telemetry_timeout:
            return "Telemetrija je zastarela ali povezava je prekinjena."
        battery = data.get("battery_percentage")
        if type(battery) is not int or not 0 <= battery <= 100:
            return "Sveze telemetrije ni z veljavno vrednostjo baterije."
        if battery < self.min_battery or data.get("battery_low") or data.get("battery_lower"):
            return f"Baterija {battery}% je pod mejo {self.min_battery}% ali Tello javlja opozorilo."
        if self._started is not None and now - self._started >= self.max_seconds:
            return f"Dosezena je najdaljsa dovoljena doba leta ({self.max_seconds:g} s)."
        return None

    def _trip(self, reason):
        with self._lock:
            if self._fault is None:
                self._fault = reason
                first = True
            else:
                first = False
        if first:
            logger.warning("Native varovalo: %s Poskusam pristati.", reason)

    def check(self):
        with self._lock:
            fault = self._fault
        reason = fault or self._reason()
        if reason:
            self._trip(reason)
            stamp, generation, data = self._snapshot()
            error = RuntimeError(reason)
            error.diagnostics = {
                "failure_kind": "native_hover_watchdog_abort",
                "reason": reason,
                "flight_elapsed_seconds": (time.monotonic() - self._started
                                            if self._started is not None else None),
                "last_telemetry_age_seconds": (time.monotonic() - stamp if stamp is not None else None),
                "telemetry_generation": generation,
                "last_telemetry": data,
            }
            raise error

    def _watch(self):
        try:
            while not self._stop.wait(self.POLL_SECONDS):
                reason = self._reason()
                if reason:
                    self._trip(reason)
                    try:
                        self.land()
                    except BaseException as exc:
                        logger.error("Native varovalo: pristanek ni potrjen: %s", exc)
                    return
        except BaseException as exc:
            self._trip(f"Napaka nadzorne niti: {type(exc).__name__}: {exc}")
            try:
                self.land()
            except BaseException as land_exc:
                logger.error("Native varovalo: pristanek ni potrjen: %s", land_exc)

    @staticmethod
    def _attach_landing_error(primary, landing_error):
        text = f"Pristanek ni potrjen: {type(landing_error).__name__}: {landing_error}"
        try:
            primary.landing_error = text
            diagnostics = getattr(primary, "diagnostics", None)
            if isinstance(diagnostics, dict):
                diagnostics["landing_error"] = text
                landing_diagnostics = getattr(landing_error, "diagnostics", None)
                if landing_diagnostics is not None:
                    diagnostics["landing"] = landing_diagnostics
            if getattr(landing_error, "diagnostics", None) is not None:
                primary.landing_diagnostics = landing_error.diagnostics
            if hasattr(primary, "add_note"):
                primary.add_note(text)
        except Exception:
            pass
        report_path = getattr(primary, "failure_report_path", None)
        if report_path:
            try:
                from pathlib import Path
                from ..capture.reliability import write_failure_report_safely
                write_failure_report_safely(Path(report_path).parent, primary)
            except Exception as report_error:
                logger.error("Diagnostike pristanka ni mogoče dopisati: %s", report_error)

    @staticmethod
    def _attach_cleanup_error(primary, cleanup_error):
        text = f"Native hover cleanup failed: {type(cleanup_error).__name__}: {cleanup_error}"
        try:
            errors = list(getattr(primary, "cleanup_errors", []))
            if text not in errors:
                errors.append(text)
            primary.cleanup_errors = errors
            diagnostics = getattr(primary, "diagnostics", None)
            if isinstance(diagnostics, dict):
                diagnostics["cleanup_errors"] = errors
            if hasattr(primary, "add_note"):
                primary.add_note(text)
        except Exception:
            pass

    def land(self):
        """Send one land command; report the ground state as unverified."""
        if not self._takeoff_attempted:
            return True
        with self._land_lock:
            if self._land_finished.is_set():
                if self._landing_error is not None:
                    raise self._landing_error
                return self._landing_confirmed

            command_time = time.monotonic()
            with self._lock:
                self._land_command_time = command_time
                self._land_armed = True
                self._post_land_telemetry_samples = 0
            send_error = None
            try:
                self._landing_send_result = self.backend.land()
                if self._landing_send_result is False:
                    send_error = RuntimeError("TelloPy ni uspel poslati ukaza za pristanek.")
            except BaseException as exc:
                send_error = exc

            deadline = time.monotonic() + self.LAND_TIMEOUT
            next_retry = time.monotonic() + 1.0
            try:
                while time.monotonic() < deadline:
                    now = time.monotonic()
                    if self._laboratory_landing_retries and now >= next_retry:
                        try:
                            self._landing_send_result = self.backend.land()
                        except Exception as exc:
                            send_error = exc
                        next_retry = now + 1.0
                    with self._lock:
                        stamp = self._last
                        post_samples = self._post_land_telemetry_samples
                    if (not self._laboratory_landing_retries
                            and post_samples >= self.GROUND_SAMPLES and stamp is not None
                            and now - stamp <= self.telemetry_timeout):
                        break
                    time.sleep(self.POLL_SECONDS)

                stamp, generation, data = self._snapshot()
                age = time.monotonic() - stamp if stamp is not None else None
                detail = f" Napaka posiljanja ukaza: {send_error}" if send_error else ""
                failure = RuntimeError(
                    "PRISTANEK NI POTRJEN: ukaz je bil poslan, pomen native talnih "
                    "indikatorjev pa ni preverjen. Ob izgubi povezave pristanek ni zagotovljen." + detail)
                self._landing_diagnostics = {
                    "failure_kind": "native_landing_state_unverified",
                    "land_send_result": self._landing_send_result,
                    "landing_status": "unverified",
                    "ground_state_semantics_confirmed": False,
                    "telemetry_received_after_land_command": self._post_land_telemetry_samples,
                    "last_telemetry_age_seconds": age,
                    "telemetry_generation": generation,
                    "last_telemetry": data,
                    "flight_command_packets": self._flight_command_packets(),
                    "flight_command_responses": self._flight_command_responses(),
                }
                failure.diagnostics = self._landing_diagnostics
                raise failure
            except BaseException as exc:
                self._landing_error = exc
                with self._lock:
                    self._land_armed = False
                self._land_finished.set()
                raise

    def laboratory_report(self):
        stamp, generation, data = self._snapshot()
        with self._lock:
            history = list(self._telemetry_history)
        return {"landing_unconfirmed": self.landing_unconfirmed,
                "last_telemetry": data, "telemetry_generation": generation,
                "telemetry_history": history,
                "flight_command_packets": self._flight_command_packets(),
                "flight_command_responses": self._flight_command_responses()}

    def request_land_again(self):
        if not self.landing_unconfirmed:
            raise RuntimeError("Ni nepotrjenega native leta.")
        return self.backend.land()

    def _flight_command_packets(self):
        getter = getattr(self.backend, "get_flight_command_packets", None)
        return getter() if callable(getter) else None

    def _flight_command_responses(self):
        getter = getattr(self.backend, "get_flight_command_responses", None)
        return getter() if callable(getter) else None
    def _validate_preflight(self):
        report = self._preflight_report()
        if not report["telemetry_fresh"]:
            reason = "Vzlet zavrnjen: native telemetrija ni sveza."
        elif not report["battery_safe_for_configured_limit"]:
            reason = "Vzlet zavrnjen: baterija ne izpolnjuje nastavljene varnostne meje."
        elif not self.ground_confirmed:
            reason = "Vzlet zavrnjen: operater ni potrdil talnega stanja in mirujočih motorjev."
        elif report["ground_telemetry_conflicts"]:
            reason = ("Vzlet zavrnjen: telemetrija nasprotuje uporabnikovi potrditvi talnega "
                      f"stanja ({', '.join(report['ground_telemetry_conflicts'])}).")
        else:
            reason = None
        if reason:
            report["reason"] = reason
            error = RuntimeError(reason)
            error.diagnostics = {
                "failure_kind": "native_preflight_rejected",
                "phase": "preflight",
                **report,
            }
            fields = report.get("fields") or {}
            logger.warning("Native preflight zavrnjen: %s (baterija=%s%%, višina=%s, em_sky=%s).",
                           reason, fields.get("battery_percentage"), fields.get("height"), fields.get("em_sky"))
            logger.debug("Native preflight snapshot: %s",
                         json.dumps(error.diagnostics, ensure_ascii=False, default=repr))
            raise error

    @contextmanager
    def flight(self):
        event = self.backend.EVENT_FLIGHT_DATA
        self.backend.subscribe(event, self._telemetry_callback)
        self._subscribed = True
        primary_error = None
        try:
            self._updated.wait(self.PREFLIGHT_TIMEOUT)
            self._validate_preflight()

            self._started = time.monotonic()
            self._thread = Thread(target=self._watch, name="native-hover-guard", daemon=False)
            self._thread.start()
            _, previous_generation, _ = self._snapshot()
            # Mark ambiguity immediately before the one and only takeoff send.
            self._takeoff_attempted = True
            if self.backend.takeoff() is False:
                raise RuntimeError("Native ukaz vzleta ni bil poslan; kljub temu poskusam pristanek.")

            deadline = time.monotonic() + self.TAKEOFF_TIMEOUT
            while time.monotonic() < deadline:
                self.check()
                stamp, generation, data = self._snapshot()
                if (generation > previous_generation and stamp is not None
                        and time.monotonic() - stamp <= self.telemetry_timeout
                        and type(data.get("height")) is int and data["height"] > 0
                        and data.get("em_sky") == 1):
                    break
                time.sleep(self.POLL_SECONDS)
            else:
                raise RuntimeError("Vzlet ni potrjen s svezo telemetrijo visine.")

            settle_deadline = time.monotonic() + self.SETTLE_SECONDS
            while time.monotonic() < settle_deadline:
                self.check()
                time.sleep(min(self.POLL_SECONDS, settle_deadline - time.monotonic()))
            yield self
            self.check()
        except BaseException as exc:
            primary_error = exc
            raise
        finally:
            landing_error = None
            cleanup_errors = []
            try:
                self.land()
            except BaseException as exc:
                landing_error = exc
                if primary_error is not None:
                    self._attach_landing_error(primary_error, exc)
                else:
                    raise
            finally:
                self._stop.set()
                if self._thread is not None:
                    try:
                        self._thread.join()
                    except BaseException as exc:
                        cleanup_errors.append(exc)
                if self._subscribed and not self.landing_unconfirmed:
                    try:
                        self.backend.unsubscribe(event, self._telemetry_callback)
                    except BaseException as exc:
                        cleanup_errors.append(exc)
                    self._subscribed = False
            if cleanup_errors:
                target = primary_error or landing_error
                if target is not None:
                    for cleanup_error in cleanup_errors:
                        self._attach_cleanup_error(target, cleanup_error)
                else:
                    raise cleanup_errors[0]
            if landing_error is not None and primary_error is None:
                raise landing_error

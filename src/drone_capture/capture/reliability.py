"""Inline, serial native-photo reliability runs with durable partial results."""

from datetime import datetime
from pathlib import Path
import csv
import json
import logging
import statistics
import time

from ..validation import validate_capture_interval, validate_capture_timeout

logger = logging.getLogger(__name__)


def ensure_empty_output_dir(output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    if any(output_dir.iterdir()):
        raise FileExistsError(f"Mapa rezultatov ni prazna: {output_dir}")


def prepare_photo_hover_output(output_dir: Path) -> tuple[Path, Path, Path]:
    """Create isolated preflight/capture folders and prove they are writable.

    Existing results are never removed. Call before opening a flight operation.
    """
    output_dir = Path(output_dir)
    output_dir.mkdir(parents=True, exist_ok=False)
    preflight_dir = output_dir / "preflight"
    capture_dir = output_dir / "capture"
    preflight_dir.mkdir()
    capture_dir.mkdir()
    for directory in (output_dir, preflight_dir, capture_dir):
        probe = directory / ".write_probe"
        with probe.open("x", encoding="utf-8") as stream:
            stream.write("ok")
        probe.unlink()
    return output_dir, preflight_dir, capture_dir


def write_failure_report(output_dir: Path, error: BaseException, *, context=None) -> dict:
    diagnostics = getattr(error, "diagnostics", None)
    kind = ((diagnostics or {}).get("failure_kind") or
            ("timeout_without_structured_diagnostics" if isinstance(error, TimeoutError)
             else "unclassified_failure"))
    payload = {
        "failure_kind": kind,
        "error_type": type(error).__name__,
        "message": str(error),
        "diagnostics": diagnostics,
        "landing_error": getattr(error, "landing_error", None),
        "landing_diagnostics": getattr(error, "landing_diagnostics", None),
        "cleanup_errors": getattr(error, "cleanup_errors", []),
        "context": context or {},
    }
    # Serialize before opening the report: non-JSON protocol objects must not
    # leave a truncated file that hides the original timeout.
    serialized = json.dumps(payload, indent=2, ensure_ascii=False,
                            default=lambda value: {"type": type(value).__name__, "repr": repr(value)}) + "\n"
    payload = json.loads(serialized)
    output_dir.mkdir(parents=True, exist_ok=True)
    path = output_dir / "failure.json"
    try:
        with path.open("x", encoding="utf-8") as stream:
            stream.write(serialized)
    except FileExistsError:
        existing = json.loads(path.read_text(encoding="utf-8"))
        landing_error = getattr(error, "landing_error", None)
        landing_diagnostics = getattr(error, "landing_diagnostics", None)
        cleanup_errors = getattr(error, "cleanup_errors", [])
        if landing_error:
            diagnostics = existing.get("diagnostics")
            if isinstance(diagnostics, dict):
                diagnostics["landing_error"] = landing_error
                if landing_diagnostics is not None:
                    diagnostics["landing"] = landing_diagnostics
                if cleanup_errors:
                    diagnostics["cleanup_errors"] = cleanup_errors
            else:
                existing["landing_error"] = landing_error
        if landing_diagnostics is not None:
            existing["landing_diagnostics"] = landing_diagnostics
        if cleanup_errors:
            existing["cleanup_errors"] = cleanup_errors
        secondary = {"error_type": type(error).__name__, "message": str(error),
                     "context": context or {}}
        if landing_error:
            secondary["landing_error"] = landing_error
        if landing_diagnostics is not None:
            secondary["landing_diagnostics"] = landing_diagnostics
        if cleanup_errors:
            secondary["cleanup_errors"] = cleanup_errors
        errors = existing.get("secondary_errors", [])
        repeats_primary = (existing.get("error_type") == secondary["error_type"]
                           and existing.get("message") == secondary["message"]
                           and existing.get("context", {}) == secondary["context"])
        if not repeats_primary and secondary not in errors:
            errors = existing.setdefault("secondary_errors", errors)
            errors.append(secondary)
        path.write_text(json.dumps(existing, indent=2, ensure_ascii=False,
                                   default=lambda value: {"type": type(value).__name__,
                                                          "repr": repr(value)}) + "\n",
                         encoding="utf-8")
        return existing
    return payload


def write_failure_report_safely(output_dir: Path, error: BaseException, *, context=None) -> dict | None:
    """Best-effort report without replacing the operation's original exception."""
    try:
        payload = write_failure_report(output_dir, error, context=context)
        try:
            error.failure_report_path = str(Path(output_dir) / "failure.json")
        except Exception:
            pass
        return payload
    except Exception as report_error:
        detail = {"error_type": type(report_error).__name__, "message": str(report_error)}
        try:
            error.failure_report_error = detail
        except Exception:
            pass
        logger.error("Ne morem zapisati failure.json: %s: %s", detail["error_type"], detail["message"])
        diagnostics = getattr(error, "diagnostics", None)
        return {
            "failure_kind": ((diagnostics or {}).get("failure_kind") or "unclassified_failure"),
            "error_type": type(error).__name__, "message": str(error),
            "diagnostics": diagnostics, "failure_report_error": detail,
        }


def format_timeout_observations(failure: dict) -> list[str]:
    """Render observed symptoms only; never infer a root cause."""
    diagnostics = failure.get("diagnostics") or {}
    lines = []
    telemetry = diagnostics.get("telemetry_packets")
    valid_packets = diagnostics.get("valid_drone_packets")
    if telemetry is not None:
        lines.append(f"Veljavni paketi telemetrije med zahtevo: {telemetry}.")
    if valid_packets == 0:
        lines.append("Med zahtevo ni bil opažen noben veljaven paket Tella.")
    alive = diagnostics.get("receiver_thread_alive_at_timeout")
    if alive is False:
        lines.append("Sprejemna nit ob timeoutu ni bila živa.")
    elif alive is True:
        lines.append("Sprejemna nit je bila ob timeoutu še živa.")
    else:
        lines.append("Živosti sprejemne niti ni bilo mogoče ugotoviti.")
    exception = diagnostics.get("receiver_exception")
    if exception:
        lines.append(f"Zabeležena izjema sprejema: {exception.get('type')}: {exception.get('message')}.")
    if diagnostics.get("photo_command_confirmation") == "not_observed_or_not_correlatable":
        lines.append("Potrditve foto ukaza ni bilo mogoče opaziti ali zanesljivo povezati.")
    elif diagnostics.get("photo_command_response"):
        lines.append("Opažen je ujemajoč se odgovor, vendar njegov statusni pomen ni znan.")
    if any(event.get("event") == "disconnected"
           for event in (diagnostics.get("connection_events_during_request")
                         or diagnostics.get("connection_events") or [])):
        lines.append("TelloPy je med zahtevo objavil dogodek odklopa.")
    return lines


def summarize_photo_reliability(output_dir: Path, rows: list[dict], *, planned: int,
                                quality: str, interval_seconds: float, failure=None, post_transfer_delay_seconds=0.0) -> dict:
    def median(field):
        values = [row[field] for row in rows if row.get(field) is not None]
        return statistics.median(values) if values else None

    summary = {
        "planned_requests": planned,
        "successful_requests": len(rows),
        "quality": quality,
        "write_mode": "inline",
        "interval_seconds": interval_seconds,
        "post_transfer_delay_seconds": post_transfer_delay_seconds,
        "median_request_seconds": median("request_seconds"),
        "median_first_data_seconds": median("first_data_seconds"),
        "median_data_transfer_seconds": median("data_transfer_seconds"),
        "median_write_seconds": median("write_seconds"),
        "median_bytes": median("bytes"),
        "failure_kind": failure.get("failure_kind") if failure else None,
        "failure_message": failure.get("message") if failure else None,
    }
    try:
        (output_dir / "summary.json").write_text(
            json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    except Exception as summary_error:
        if failure is None:
            raise
        summary["summary_write_error"] = {
            "error_type": type(summary_error).__name__, "message": str(summary_error),
        }
        logger.error("Ne morem zapisati summary.json: %s: %s", type(summary_error).__name__, summary_error)
    return summary


def run_photo_reliability_test(drone, output_dir: Path, *, count=15, quality="low",
                               interval_seconds=1.0, timeout=30.0, post_transfer_delay_seconds=0.0,
                               raise_on_failure=False) -> dict:
    """Run one native session; save each successful JPEG inline and abort on first error."""
    if type(count) is not int or count < 1:
        raise ValueError("count mora biti pozitivno celo stevilo.")
    validate_capture_interval(interval_seconds)
    validate_capture_interval(post_transfer_delay_seconds)
    validate_capture_timeout(timeout)
    ensure_empty_output_dir(output_dir)
    rows = []
    fields = ["post_transfer_delay_seconds", "start_gap_seconds", "request_id", "index", "requested_at", "quality", "request_seconds",
              "first_data_seconds", "data_transfer_seconds", "validation_seconds",
              "data_packets", "duplicate_packets", "bytes", "write_seconds", "filename"]
    csv_path = output_dir / "measurements.csv"
    failure = None
    failure_exception = None
    with csv_path.open("x", newline="", encoding="utf-8") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        stream.flush()
        try:
            drone.set_photo_quality(quality)
            previous_start = None
            previous_completed = None
            for index in range(count):
                if previous_start is not None:
                    time.sleep(max(0.0, max(previous_start + interval_seconds,
                                           previous_completed + post_transfer_delay_seconds) - time.monotonic()))
                started = time.monotonic()
                requested_at = datetime.now().astimezone().isoformat(timespec="milliseconds")
                try:
                    photo = drone.take_photo(timeout=timeout)
                except Exception as exc:
                    failure_exception = exc
                    failure = write_failure_report_safely(output_dir, exc, context={
                        "test": "photo_reliability", "index": index + 1,
                        "successful_requests": len(rows), "planned_requests": count,
                        "quality": quality, "interval_seconds": interval_seconds,
                        "post_transfer_delay_seconds": post_transfer_delay_seconds,
                        "write_mode": "inline", "timeout_seconds": timeout,
                        "requested_at": requested_at,
                    })
                    break
                completed = time.monotonic()
                filename = f"photo_{index + 1:03d}_{datetime.now():%H%M%S_%f}.jpg"
                write_started = time.monotonic()
                with (output_dir / filename).open("xb") as image_stream:
                    image_stream.write(photo.jpeg)
                write_seconds = time.monotonic() - write_started
                row = {
                    "post_transfer_delay_seconds": post_transfer_delay_seconds,
                    "start_gap_seconds": started - previous_start if previous_start is not None else None,
                    "request_id": getattr(photo, "request_id", None), "index": index + 1,
                    "requested_at": requested_at, "quality": quality,
                    "request_seconds": time.monotonic() - started,
                    "first_data_seconds": getattr(photo, "first_data_seconds", None),
                    "data_transfer_seconds": getattr(photo, "data_transfer_seconds", None),
                    "validation_seconds": getattr(photo, "validation_seconds", None),
                    "data_packets": getattr(photo, "data_packets", None),
                    "duplicate_packets": getattr(photo, "duplicate_packets", None),
                    "bytes": len(photo.jpeg), "write_seconds": write_seconds,
                    "filename": filename,
                }
                writer.writerow(row)
                stream.flush()
                rows.append(row)
                previous_start = started
                previous_completed = completed
        except Exception as exc:
            failure_exception = exc
            failure = write_failure_report_safely(output_dir, exc, context={
                "test": "photo_reliability", "phase": "setup_or_inline_write",
                "successful_requests": len(rows), "planned_requests": count,
                "quality": quality, "interval_seconds": interval_seconds,
                        "post_transfer_delay_seconds": post_transfer_delay_seconds,
                "write_mode": "inline", "timeout_seconds": timeout,
            })
    summary = summarize_photo_reliability(output_dir, rows, planned=count, quality=quality,
                                          interval_seconds=interval_seconds, failure=failure,
                                          post_transfer_delay_seconds=post_transfer_delay_seconds)
    if raise_on_failure and failure_exception is not None:
        raise failure_exception
    return summary


def run_photo_cooldown_test(drone, output_dir: Path, *, delays=(0.5, 0.25, 0.0), count=15,
                            interval_seconds=1.0, timeout=30.0):
    """Same-session exploratory blocks, stop on first failure; no reconnect/retry.

    Descending delay tests the conservative option first. Block order and session
    age confound reliability; a completed block is not a reliability guarantee.
    """
    if not delays:
        raise ValueError("Navedi vsaj en premor.")
    for delay in delays:
        validate_capture_interval(delay)
    ensure_empty_output_dir(output_dir)
    summaries = []
    for index, delay in enumerate(delays, 1):
        if index > 1:
            time.sleep(delay)  # Also respect the pause across successful block boundaries.
        logger.info("Blok %s/%s: premor po JPEG %g s, %s zahtev.", index, len(delays), delay, count)
        summary = run_photo_reliability_test(
            drone, output_dir / f"block_{index:02d}_delay_{delay:g}", count=count,
            quality="low", interval_seconds=interval_seconds, timeout=timeout,
            post_transfer_delay_seconds=delay)
        summaries.append(summary)
        (output_dir / "cooldown_summary.json").write_text(
            json.dumps(summaries, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
        if summary["failure_kind"]:
            break
    return summaries

"""Inline, serial native-photo reliability runs with durable partial results."""

from datetime import datetime
from pathlib import Path
import csv
import json
import statistics
import time

from ..validation import validate_capture_interval, validate_capture_timeout


def ensure_empty_output_dir(output_dir: Path) -> None:
    output_dir.mkdir(parents=True, exist_ok=True)
    if any(output_dir.iterdir()):
        raise FileExistsError(f"Mapa rezultatov ni prazna: {output_dir}")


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
        return json.loads(path.read_text(encoding="utf-8"))
    return payload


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
    (output_dir / "summary.json").write_text(
        json.dumps(summary, indent=2, ensure_ascii=False) + "\n", encoding="utf-8")
    return summary


def run_photo_reliability_test(drone, output_dir: Path, *, count=15, quality="low",
                               interval_seconds=1.0, timeout=30.0, post_transfer_delay_seconds=0.0) -> dict:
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
                    failure = write_failure_report(output_dir, exc, context={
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
            failure = write_failure_report(output_dir, exc, context={
                "test": "photo_reliability", "phase": "setup_or_inline_write",
                "successful_requests": len(rows), "planned_requests": count,
                "quality": quality, "interval_seconds": interval_seconds,
                        "post_transfer_delay_seconds": post_transfer_delay_seconds,
                "write_mode": "inline", "timeout_seconds": timeout,
            })
    return summarize_photo_reliability(output_dir, rows, planned=count, quality=quality,
                                       interval_seconds=interval_seconds, failure=failure,
                                       post_transfer_delay_seconds=post_transfer_delay_seconds)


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
        print(f"Blok {index}/{len(delays)}: premor po JPEG {delay:g} s, {count} zahtev.", flush=True)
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

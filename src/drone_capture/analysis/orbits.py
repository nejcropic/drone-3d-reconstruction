"""Compare recorded flight references, measurements and capture decisions offline."""

from dataclasses import dataclass
import csv
import math
from pathlib import Path
from statistics import fmean

from ._orbit_charts import write_orbit_charts


@dataclass(frozen=True)
class OrbitSource:
    name: str
    flight: Path
    captures: Path
    reference_basis: str = "logged"


@dataclass(frozen=True)
class OrbitSample:
    elapsed: float
    reference: tuple[float, float, float]
    position: tuple[float, float, float] | None
    yaw: float | None
    pose_age: float | None
    position_error: float | None
    yaw_error: float | None
    radial_error: float | None


@dataclass(frozen=True)
class OrbitReport:
    source: OrbitSource
    samples: list[OrbitSample]
    captures: list[dict]
    summary: dict


def discover_orbits(root: Path) -> list[OrbitSource]:
    archive = root / "_old"
    sources = [OrbitSource(
        "Jan – arhiv", archive / "REZULTATI/finalni_let_2_9_1.csv",
        archive / "DATASET/capture_20260826_172530/capture_metadata.csv", "measured_angle",
    )]
    sources.extend(
        OrbitSource(folder.name, folder / "flight.csv", folder / "capture_metadata.csv")
        for folder in sorted((root / "data/orbits").glob("*/"))
    )
    return [source for source in sources if source.flight.is_file() and source.captures.is_file()]


def _number(row: dict, field: str, *, optional: bool = False) -> float | None:
    value = row.get(field)
    if optional and not value:
        return None
    try:
        result = float(value)
    except (TypeError, ValueError):
        raise ValueError(f"Manjka število ali pa je neveljavno v stolpcu {field}.") from None
    if not math.isfinite(result):
        raise ValueError(f"Stolpec {field} mora vsebovati končno število.")
    return result


def _boolean(row: dict, field: str) -> bool:
    value = row[field].strip().lower()
    if value not in ("true", "false"):
        raise ValueError(f"Stolpec {field} mora vsebovati True ali False.")
    return value == "true"


def _read_rows(path: Path, required: str):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        reader = csv.DictReader(stream)
        missing = set(required.split()) - set(reader.fieldnames or ())
        if missing:
            raise ValueError(f"{path.name}: manjkajo stolpci {', '.join(sorted(missing))}.")
        for row in reader:
            if None in row or None in row.values():
                raise ValueError(f"{path.name}, vrstica {reader.line_num}: napačno število polj.")
            yield row


def _read_flight(path: Path) -> list[OrbitSample]:
    samples = []
    for row in _read_rows(path, "elapsed tracking_valid pose_age x y z yaw x_ref y_ref z_ref yaw_ref"):
        elapsed = _number(row, "elapsed")
        if elapsed < 0 or (samples and elapsed <= samples[-1].elapsed):
            raise ValueError("`elapsed` mora naraščati in biti nenegativen.")
        reference = tuple(_number(row, field) for field in ("x_ref", "y_ref", "z_ref"))
        yaw_reference = _number(row, "yaw_ref")
        position = yaw = position_error = yaw_error = radial_error = None
        if _boolean(row, "tracking_valid"):
            position = tuple(_number(row, field) for field in ("x", "y", "z"))
            position_error = math.dist(position, reference)
            yaw = _number(row, "yaw")
            yaw_error = abs((yaw - yaw_reference + 180) % 360 - 180)
            radial_error = _number(row, "radial_error", optional=True)
        age = _number(row, "pose_age", optional=True)
        if age is not None and age < 0:
            raise ValueError("`pose_age` mora biti nenegativen.")
        samples.append(OrbitSample(elapsed, reference, position, yaw, age, position_error, yaw_error, radial_error))
    if len(samples) < 2:
        raise ValueError("Dnevnik obleta mora imeti vsaj dva vzorca.")
    return samples


def _read_captures(path: Path, samples: list[OrbitSample]) -> list[dict]:
    by_time = {sample.elapsed: sample for sample in samples}
    captures = []
    for row in _read_rows(path, "circle_elapsed_s filename write_success"):
        elapsed = _number(row, "circle_elapsed_s")
        if elapsed not in by_time:
            raise ValueError(f"Zajem pri t={elapsed:g} s nima ustreznega vzorca v dnevniku obleta.")
        sample = by_time[elapsed]
        saved = _boolean(row, "write_success")
        accepted = "accepted" not in row or _boolean(row, "accepted")
        if saved and not row["filename"].strip():
            raise ValueError(f"Pri shranjenem zajemu pri t={elapsed:g} s manjka ime slike.")
        x, y, z = sample.position if sample.position is not None else (None, None, None)
        captures.append({
            "elapsed_s": elapsed, "filename": row["filename"], "saved": saved, "usable": saved and accepted,
            "angle_deg": _number(row, "actual_orbit_progress_deg", optional=True),
            "x_m": x, "y_m": y, "z_m": z, "yaw_deg": sample.yaw,
            "tracking_valid": sample.position is not None, "pose_age_s": sample.pose_age,
            "reason": row.get("reason") or row.get("write_error", ""),
        })
    return captures


def _rmse(values) -> float | None:
    finite = [value for value in values if value is not None]
    return math.sqrt(fmean(value ** 2 for value in finite)) if finite else None


def _longest_invalid(samples: list[OrbitSample]) -> float:
    start = None
    longest = 0.0
    for sample in samples:
        if start is not None:
            longest = max(longest, sample.elapsed - start)
        if sample.position is not None:
            start = None
        elif start is None:
            start = sample.elapsed
    return longest


def _compare(source: OrbitSource) -> OrbitReport:
    samples = _read_flight(source.flight)
    captures = _read_captures(source.captures, samples)
    usable = [row for row in captures if row["usable"]]
    saved_times = [row["elapsed_s"] for row in captures if row["saved"]]
    angles = [row["angle_deg"] for row in usable]
    max_gap = None
    if angles and None not in angles:
        wrapped = sorted({angle % 360 for angle in angles})
        max_gap = max(b - a for a, b in zip(wrapped, [*wrapped[1:], wrapped[0] + 360]))
    summary = {
        "session": source.name, "reference_basis": source.reference_basis,
        "flight_csv": str(source.flight), "capture_csv": str(source.captures),
        "first_sample_s": samples[0].elapsed, "last_sample_s": samples[-1].elapsed,
        "samples": len(samples),
        "position_rmse_m": _rmse(sample.position_error for sample in samples),
        "yaw_rmse_deg": _rmse(sample.yaw_error for sample in samples),
        "radial_rmse_m": _rmse(sample.radial_error for sample in samples),
        "tracking_valid_fraction": sum(sample.position is not None for sample in samples) / len(samples),
        "longest_invalid_s": _longest_invalid(samples),
        "max_sample_gap_s": max(b.elapsed - a.elapsed for a, b in zip(samples, samples[1:])),
        "capture_span_s": max(saved_times) - min(saved_times) if saved_times else None,
        "saved_images": len(saved_times), "usable_images": len(usable),
        "max_circular_gap_deg": max_gap,
    }
    return OrbitReport(source, samples, captures, summary)


def _write_csv(path: Path, fields: list[str], rows) -> None:
    with path.open("x", encoding="utf-8-sig", newline="") as stream:
        writer = csv.DictWriter(stream, fieldnames=fields)
        writer.writeheader()
        writer.writerows(rows)


def compare_orbits(sources: list[OrbitSource], output: Path) -> list[OrbitReport]:
    """Validate all selected logs, then export the comparison to a new folder."""
    reports = []
    for source in sources:
        try:
            reports.append(_compare(source))
        except (ValueError, OSError) as error:
            raise ValueError(f"{source.name}: {error}") from error
    if not reports:
        raise ValueError("Izberi vsaj en oblet.")
    output.mkdir(parents=True, exist_ok=False)
    _write_csv(output / "summary.csv", list(reports[0].summary), (report.summary for report in reports))
    fields = ["session", "elapsed_s", "filename", "saved", "usable", "angle_deg",
              "x_m", "y_m", "z_m", "yaw_deg", "tracking_valid", "pose_age_s", "reason"]
    _write_csv(output / "captures.csv", fields,
               ({"session": report.source.name, **capture} for report in reports for capture in report.captures))
    write_orbit_charts(output, reports)
    return reports

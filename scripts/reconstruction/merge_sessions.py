"""Join flights around one unmoved object, such as single heights or a recapture, into one session folder.

The result has the files of one recorded flight, so selection, calibration and reconstruction use it
unchanged. Only images and samples recorded under closed-loop control are kept. Flights follow each
other on a common time axis with a pause that no pose interpolation can bridge.
"""

import argparse
import csv
import json
import shutil
from pathlib import Path
from statistics import median

from scripts.reconstruction.analyze_physical_orbit import _planned_heights, _rows

PAUSE_S = 1.0
POSE_LEAD_S = 0.5  # poses before the first image: the video delay looks back in time
TABLES = {"frames.csv": ("observed_monotonic_seconds",), "poses.csv": ("received_monotonic_seconds",),
          "flight.csv": ("time",), "rc.csv": ("started", "completed")}
SAME = ("center_xz_m", "radius_m", "nose_axis", "object_radius_m")


def merge(sessions, output):
    sessions, output = [Path(s).resolve() for s in sessions], Path(output).resolve()
    if len(set(sessions)) < 2 or len(set(sessions)) != len(sessions):
        raise ValueError("Expected at least two different sessions.")
    results = [json.loads((s / "result.json").read_text(encoding="utf-8")) for s in sessions]
    for session, result in zip(sessions, results):
        if None in (result.get("control_start"), result.get("control_end")):
            raise ValueError(f"{session} has no recorded closed-loop flight.")
        if (result["body"] != results[0]["body"] or result.get("synthetic") != results[0].get("synthetic")
                or any(result["settings"].get(k) != results[0]["settings"].get(k) for k in SAME)):
            raise ValueError(f"{session} was flown with another body, object or circle.")
    output.mkdir(parents=True, exist_ok=False)
    (output / "frames").mkdir()
    rows, heights, base, begin, elapsed = {name: [] for name in TABLES}, {}, None, 0.0, 0.0
    for index, (session, result) in enumerate(zip(sessions, results), 1):
        start, end = result["control_start"], result["control_end"]
        shift = begin - start
        tables = {}
        for name, clocks in TABLES.items():
            earliest = start - POSE_LEAD_S if name == "poses.csv" else start
            tables[name] = [r for r in _rows(session / name) if earliest <= float(r[clocks[0]]) <= end]
            for row in tables[name]:
                row.update({c: repr(float(row[c]) + shift) for c in clocks if row[c]})
        if not tables["frames.csv"] or not tables["poses.csv"]:
            raise ValueError(f"{session} has no images or poses recorded under control.")
        stamped = [r for r in tables["poses.csv"] if r["source_timestamp_seconds"]]
        if stamped:
            # Keep one receive minus source offset for all flights: the camera delay may refer to the source clock.
            offset = median(float(r["received_monotonic_seconds"]) - float(r["source_timestamp_seconds"]) for r in stamped)
            base = offset if base is None else base
            for row in stamped:
                row["source_timestamp_seconds"] = repr(float(row["source_timestamp_seconds"]) + offset - base)
        for row in tables["poses.csv"]:
            row["session_generation"] = "0"
        for row in tables["frames.csv"]:
            name = f"{index:02}_{row['filename']}"
            if (session / "frames" / row["filename"]).is_file():
                shutil.copyfile(session / "frames" / row["filename"], output / "frames" / name)
            row["filename"] = name
        first = float(tables["flight.csv"][0]["elapsed"]) if tables["flight.csv"] else 0.0
        for row in tables["flight.csv"]:
            row["elapsed"] = repr(float(row["elapsed"]) - first + elapsed)
        for name in TABLES:
            rows[name] += tables[name]
        heights = _planned_heights(result) | heights
        begin += end - start + PAUSE_S
        elapsed += end - start
    for name, values in rows.items():
        if not values:
            continue
        with (output / name).open("x", encoding="utf-8", newline="") as stream:
            writer = csv.DictWriter(stream, fieldnames=list(dict.fromkeys(k for row in values for k in row)), restval="")
            writer.writeheader()
            writer.writerows(values)
    planned = sorted(heights)
    keys = ("body", "synthetic", "rc_limit", "strategy", "pose_basis")
    merged = {k: results[0].get(k) for k in keys} | {
        "merged_sessions": [str(s) for s in sessions],
        "settings": {k: v for k, v in results[0]["settings"].items() if k != "arcs"} | {"heights_y_m": planned},
        "flight_settings": {"heights_y_m": [heights[p] for p in planned]},
        "landing_confirmed": all(r.get("landing_confirmed") for r in results),
        "reference_completed": all(r.get("reference_completed") for r in results),
        "termination": "; ".join(str(r.get("termination")) for r in results),
    }
    (output / "result.json").write_text(json.dumps(merged, indent=2, allow_nan=False) + "\n", encoding="utf-8")
    return {"images": len(rows["frames.csv"]), "poses": len(rows["poses.csv"]), "heights_y_m": planned}


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", type=Path, nargs="+", help="Session folders of flights around the same object.")
    parser.add_argument("--output", type=Path, required=True, help="New session folder.")
    args = parser.parse_args(argv)
    print(json.dumps(merge(args.sessions, args.output), indent=2))


if __name__ == "__main__":
    main()

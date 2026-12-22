"""Repeated baseline and improved experiments: statistics, acceptance criteria, table and plot.

The criteria were fixed before any improved flight was recorded. Three repetitions per group support a
descriptive comparison; the exact permutation test cannot reach p < 0.1 with them.
"""

import argparse
import csv
import json
import math
from itertools import combinations
from pathlib import Path
from statistics import fmean, stdev

from scripts.reconstruction.compare_workflows import compare

MIN_REPETITIONS = 3
# metric: (label, unit, better, limit for every single repetition or None)
METRICS = {
    "orbit_position_rmse_m": ("RMSE položaja med obletom", "m", "low", 0.05),
    "orbit_yaw_rmse_deg": ("RMSE zasuka med obletom", "°", "low", 5.0),
    "control_duration_s": ("Čas zajema", "s", "low", None),
    "angular_coverage_deg": ("Kotna pokritost", "°", "high", 345.0),
    "missing_views": ("Manjkajoči odseki", "", "low", 0),
    "saved_frames": ("Posnete sličice", "", "none", None),
    "selected_images": ("Izbrane slike", "", "none", None),
    "median_selected_sharpness": ("Ostrina izbranih slik (mediana)", "", "high", None),
    "registration_fraction": ("Delež registriranih slik", "", "high", 0.95),
    "reprojection_error_px": ("Reprojekcijska napaka", "px", "low", 1.0),
    "sparse_points": ("Redke točke", "", "high", None),
    "alignment_rmse_m": ("RMSE poravnave z OptiTrackom", "m", "low", 0.01),
    "psnr_db": ("PSNR", "dB", "high", None),
    "ssim": ("SSIM", "", "high", None),
    "lpips": ("LPIPS", "", "low", None),
    "mesh_object_ssim": ("SSIM v območju objekta (2DGS)", "", "high", None),
    "size_error_max_m": ("Največja napaka mere", "m", "low", 0.005),
    "chamfer_m": ("Chamferjeva razdalja do CAD", "m", "low", 0.003),
    "f_score_2mm": ("F-mera pri 2 mm", "", "high", None),
}


def statistics(values):
    known = [float(v) for v in values if v is not None]
    if not known:
        return {"n": 0, "mean": None, "std": None, "min": None, "max": None}
    return {"n": len(known), "mean": fmean(known), "std": stdev(known) if len(known) > 1 else None,
            "min": min(known), "max": max(known)}


def permutation_p(a, b):
    """Two-sided exact test of equal means over all regroupings."""
    pooled, n = [*a, *b], len(a)
    observed = abs(fmean(a) - fmean(b))
    total = sum(pooled)
    # Beyond 20 values enumeration explodes; repetitions here number a few per group.
    if min(len(a), len(b)) < 2 or len(pooled) > 20:
        return None
    differences = [abs(sum(group) / n - (total - sum(group)) / (len(pooled) - n)) for group in combinations(pooled, n)]
    return sum(d >= observed - 1e-12 for d in differences) / len(differences)


def judge(value, better, limit):
    if limit is None or value is None:
        return None
    return value <= limit if better == "low" else value >= limit


def evaluate(rows):
    """rows maps baseline and improved to compare_workflows rows."""
    results = {}
    for name, (label, unit, better, limit) in METRICS.items():
        values = {group: [row[name] for row in members] for group, members in rows.items()}
        known = {group: [float(v) for v in v_ if v is not None] for group, v_ in values.items()}
        entry = {"label": label, "unit": unit, "better": better, "limit": limit, "values": values,
                 **{group: statistics(v) for group, v in values.items()}, "difference": None, "permutation_p": None,
                 "improved_is_better": None}
        if known["baseline"] and known["improved"]:
            entry["difference"] = fmean(known["improved"]) - fmean(known["baseline"])
            entry["permutation_p"] = permutation_p(known["baseline"], known["improved"])
            if better != "none" and entry["difference"]:
                entry["improved_is_better"] = (entry["difference"] < 0) == (better == "low")
        # A repetition without the measurement does not pass silently.
        entry["accepted"] = {group: None if limit is None or not known[group] else
                             all(judge(v, better, limit) is True for v in v_) for group, v_ in values.items()}
        results[name] = entry
    return results


def warnings_for(rows, comparable):
    found = []
    for group, members in rows.items():
        if len(members) < MIN_REPETITIONS:
            found.append(f"{group}: {len(members)} ponovitev, zahtevane so vsaj {MIN_REPETITIONS}.")
        if any(row["synthetic"] for row in members):
            found.append(f"{group}: vsebuje simulirane podatke.")
        if not all(row["landing_confirmed"] and row["reference_completed"] for row in members):
            found.append(f"{group}: vsaj en oblet ni dokončan ali pristanek ni potrjen.")
    if comparable is not True:
        found.append("Testne slike niso enake v vseh poskusih, zato PSNR, SSIM in LPIPS niso primerljivi.")
    if len({row["mesh_method"] for members in rows.values() for row in members}) > 1:
        found.append("Mreže so narejene z različnimi metodami; razlika v geometriji ni razlika strategije zajema.")
    return found


def number(value):
    return "–" if value is None else f"{value:.4g}"


def markdown(results, warnings):
    lines = ["# Primerjava osnovne in izboljšane strategije", "", *[f"- Opozorilo: {w}" for w in warnings], "",
             "| Merilo | Osnovna (povprečje ± s, n) | Izboljšana (povprečje ± s, n) | Razlika | p | Meja | Izpolnjena |",
             "|---|---|---|---|---|---|---|"]
    for entry in results.values():
        cells = [f"{number(entry[g]['mean'])} ± {number(entry[g]['std'])} ({entry[g]['n']})" for g in ("baseline", "improved")]
        passed = "/".join({True: "da", False: "ne", None: "–"}[entry["accepted"][g]] for g in ("baseline", "improved"))
        limit = "–" if entry["limit"] is None else ("≤ " if entry["better"] == "low" else "≥ ") + number(entry["limit"])
        unit = f" ({entry['unit']})" if entry["unit"] else ""
        lines.append(f"| {entry['label']}{unit} | {cells[0]} | {cells[1]} | {number(entry['difference'])} | "
                     f"{number(entry['permutation_p'])} | {limit} | {passed} |")
    return "\n".join([*lines, "", "p je natančni permutacijski test. Pri 3 + 3 ponovitvah je najmanjši možni p 0,1.", ""])


def plot(results, path):
    import plotly.graph_objects as go
    from plotly.subplots import make_subplots

    shown = [e for e in results.values() if e["baseline"]["n"] or e["improved"]["n"]]
    if not shown:
        return
    columns = 3
    figure = make_subplots(rows=math.ceil(len(shown) / columns), cols=columns, vertical_spacing=0.06,
                           subplot_titles=[e["label"] + (f" ({e['unit']})" if e["unit"] else "") for e in shown])
    for i, entry in enumerate(shown):
        place = {"row": i // columns + 1, "col": i % columns + 1}
        for group, name, color in (("baseline", "Osnovna", "#0072b2"), ("improved", "Izboljšana", "#b64900")):
            values = [v for v in entry["values"][group] if v is not None]
            figure.add_trace(go.Scatter(x=[name] * len(values), y=values, mode="markers", name=name, showlegend=i == 0,
                                        marker={"color": color, "size": 10, "opacity": 0.7}), **place)
            if values:
                figure.add_trace(go.Scatter(x=[name], y=[fmean(values)], mode="markers", showlegend=False, hoverinfo="skip",
                                            marker={"symbol": "line-ew-open", "size": 34, "color": color,
                                                    "line": {"width": 3}}), **place)
        if entry["limit"] is not None:
            figure.add_hline(y=entry["limit"], line_dash="dash", line_color="#6b7785", **place)
    figure.update_layout(template="plotly_white", height=270 * math.ceil(len(shown) / columns), width=1050,
                         title="Posamezne ponovitve, povprečje (črtica) in meja sprejemljivosti (črtkano)")
    # Vector export for the article directly from the toolbar.
    figure.write_html(path, include_plotlyjs=True, config={"toImageButtonOptions": {"format": "svg"}})


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--baseline", nargs="+", type=Path, required=True, help="Workflow folders of the baseline flights")
    parser.add_argument("--improved", nargs="+", type=Path, required=True, help="Workflow folders of the improved flights")
    parser.add_argument("--output", type=Path, required=True)
    args = parser.parse_args(argv)
    report = compare([*args.baseline, *args.improved], args.output)
    count = len(args.baseline)
    rows = {"baseline": report["workflows"][:count], "improved": report["workflows"][count:]}
    results, warnings = evaluate(rows), warnings_for(rows, report["identical_test_image_sets"])
    summary = {"repetitions": {g: len(r) for g, r in rows.items()}, "warnings": warnings, "metrics": results}
    (args.output / "strategies.json").write_text(json.dumps(summary, indent=2, ensure_ascii=False, allow_nan=False) + "\n",
                                                 encoding="utf-8")
    (args.output / "strategies.md").write_text(markdown(results, warnings), encoding="utf-8")
    with (args.output / "strategies.csv").open("x", newline="", encoding="utf-8-sig") as stream:
        writer = csv.writer(stream)
        writer.writerow(["metric", "unit", *[f"{g}_{s}" for g in rows for s in ("n", "mean", "std", "min", "max")],
                         "difference", "permutation_p", "limit"])
        for name, e in results.items():
            writer.writerow([name, e["unit"], *[e[g][s] for g in rows for s in ("n", "mean", "std", "min", "max")],
                             e["difference"], e["permutation_p"], e["limit"]])
    plot(results, args.output / "strategies.html")
    print("\n".join(warnings) or "Brez opozoril.")
    print(f"Tabela: {args.output / 'strategies.md'}")


if __name__ == "__main__":
    main()

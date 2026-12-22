"""Body-frame drift of a recorded physical orbit against its RC commands. No hardware imports.

The implied bias is the velocity the measured FB+10 first-order model needs on top of the
commanded RC to explain the OptiTrack motion: bias = v + tau*dv/dt - K*RC(t - delay).
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from drone_capture.flight.horizontal_hold_math import FIT_GAIN

TAU_S, DELAY_S = 1.2966, 0.2869  # 15 Dec FB+10 fit, see docs/lab/2026-12-17_dinamika.md


def _rows(path):
    with path.open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def analyze(folder, *, step_s=0.5, window_s=0.25, rc_limit=None):
    folder = Path(folder)
    if rc_limit is None:
        result = folder / "result.json"
        rc_limit = json.loads(result.read_text(encoding="utf-8")).get("rc_limit", 10) if result.is_file() else 10
    poses = [r for r in _rows(folder / "poses.csv") if r["tracking_valid"] == "1"]
    t = np.array([float(r["received_monotonic_seconds"]) for r in poses])
    x, z = (np.array([float(r[k]) for r in poses]) for k in ("x_m", "z_m"))
    # Rows without tracking have no yaw.
    flight, rc = [r for r in _rows(folder / "flight.csv") if r["yaw"]], _rows(folder / "rc.csv")
    if not flight:
        raise ValueError("No closed-loop rows in flight.csv.")
    tf = np.array([float(r["time"]) for r in flight])
    yaw = np.unwrap(np.radians([float(r["yaw"]) for r in flight]))
    trc = np.array([float(r["started"]) for r in rc])
    end = tf[-1]
    samples = []
    for now in np.arange(tf[0] + window_s, min(t[-1], end + 3.0) - window_s, step_s):
        near = (t > now - window_s) & (t <= now + window_s)
        if near.sum() < 6:
            continue
        cx, cz = (np.polyfit(t[near] - now, values[near], 2) for values in (x, z))
        a = float(np.interp(now, tf, yaw))
        c, s = math.cos(a), math.sin(a)
        # Same body axes as _PoseHold: forward (cos, -sin), right (sin, cos) in world X/Z.
        velocity = np.array([cx[1] * c - cz[1] * s, cx[1] * s + cz[1] * c])
        acceleration = 2 * np.array([cx[0] * c - cz[0] * s, cx[0] * s + cz[0] * c])
        i = np.searchsorted(trc, now - DELAY_S, "right") - 1
        landing = now - DELAY_S > end
        fb, lr = (0.0, 0.0) if landing or i < 0 else (float(rc[i]["fb"]), float(rc[i]["lr"]))
        bias = velocity + TAU_S * acceleration - FIT_GAIN * np.array([fb, lr])
        samples.append(dict(time=now, landing=landing, fb=fb, lr=lr,
                            forward=velocity[0], right=velocity[1], bias=float(np.hypot(*bias))))
    control = [s["bias"] for s in samples if not s["landing"]]
    return dict(samples=samples, authority_m_s=FIT_GAIN * rc_limit,
                max_control_bias_m_s=max(control, default=float("nan")),
                max_landing_speed_m_s=max((math.hypot(s["forward"], s["right"])
                                           for s in samples if s["landing"]), default=float("nan")))


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__.splitlines()[0])
    parser.add_argument("folder", type=Path)
    args = parser.parse_args(argv)
    report = analyze(args.folder)
    start = report["samples"][0]["time"] if report["samples"] else 0.0
    print("t[s]  fwd[m/s] right[m/s]  fb  lr  implied bias[m/s]")
    for s in report["samples"]:
        rc = "LAND" if s["landing"] else f"{s['fb']:+3.0f} {s['lr']:+3.0f}"
        print(f"{s['time'] - start:5.1f} {s['forward']:+.3f} {s['right']:+.3f}  {rc:>7}  {s['bias']:.3f}")
    print(f"RC authority {report['authority_m_s']:.3f} m/s; max implied bias under control "
          f"{report['max_control_bias_m_s']:.3f} m/s; max speed after LAND {report['max_landing_speed_m_s']:.3f} m/s")


if __name__ == "__main__":
    main()

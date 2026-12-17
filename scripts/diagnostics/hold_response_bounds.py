"""Bound the horizontal RC response seen in recorded closed-loop hold trials.

Body-frame position is fitted as an unknown smooth disturbance (a polynomial in
time) plus K times the integrated first-order, delayed response to the logged
RC calls. Repeating the fit over a grid of disturbance orders, time constants,
delays and windows shows what a trial says about K: a range narrow relative to
the single FB fit constrains the channel, a wide one means the command and the
drift are confounded. Both are reported relative to that fit.
RC times are host calls, not confirmed actuation. Offline only.
"""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

from drone_capture.flight.horizontal_hold_math import FIT_GAIN

ORDERS = (1, 2, 3)
TAUS_S = (0.8, 1.3, 1.8)
DELAYS_S = (0.2, 0.29, 0.4)
PRE_S = (1.0, 0.0)  # window start before the takeoff ACK
POST_S = 0.6  # after control end; the LAND descent began 0.6-0.7 s later
# Keep fits that explain the data about as well as the best one; the floor
# stands for OptiTrack noise and unmodelled small motion.
RESIDUAL_RATIO = 2.0
RESIDUAL_FLOOR_M = 0.0005


def _rows(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def load(session):
    """Return OptiTrack-clock times (host offset), XZ, yaw and the RC call log."""
    session = Path(session)
    trial = json.loads((session / "trial.json").read_text(encoding="utf-8-sig"))
    frames = {}
    for r in _rows(session / "measurements.csv"):
        if r["tracking_valid"] == "1" and r["reported_tracking_valid"] == "1":
            frames[int(r["frame_number"])] = r
    rows = [frames[f] for f in sorted(frames)]
    source = np.array([float(r["source_timestamp_seconds"]) for r in rows])
    received = np.array([float(r["received_monotonic_seconds"]) for r in rows])
    # The source clock is uniform; host receive times are quantized on Windows.
    t = source + np.min(received - source)
    xz = np.array([[float(r["x_m"]), float(r["z_m"])] for r in rows])
    q = np.array([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in rows])
    q /= np.linalg.norm(q, axis=1)[:, None]
    x, y, z, w = q.T
    # Same -Z nose projection as _read_pose.
    yaw = np.degrees(np.arctan2(1 - 2 * (x * x + y * y), -2 * (x * z + w * y)))
    commands = _rows(session / "commands.csv")
    rc = np.array([[float(c["dispatch_monotonic_seconds"]), int(c["rc_lr"]), int(c["rc_fb"])]
                   for c in commands if c["rc_dispatch"] == "completed"])
    return trial, t, xz, yaw, rc


def response(t, times, values, tau, delay):
    """Integrated unit-gain first-order response to zero-order-held RC calls."""
    dt = 0.002
    grid = np.arange(t[0], t[-1] + dt, dt)
    index = np.searchsorted(times, grid - delay, side="right") - 1
    u = np.where(index >= 0, values[np.clip(index, 0, None)], 0.0)
    u[grid - delay > times[-1] + 0.05] = 0.0  # neutral after the last call
    a = math.exp(-dt / tau)
    v = np.zeros_like(grid)
    for i in range(1, len(grid)):
        v[i] = a * v[i - 1] + (1 - a) * u[i - 1]
    return np.interp(t, grid, np.cumsum(v) * dt)


def bounds(session):
    trial, t, xz, yaw, rc = load(session)
    ack, end = trial["takeoff_returned_at"], trial["control_ended_at"]
    if len(rc) == 0:
        raise ValueError("No completed RC calls")
    heading = math.radians(float(np.median(yaw[(t >= ack) & (t <= end)])))
    c, s = math.cos(heading), math.sin(heading)
    body = {"fb": c * xz[:, 0] - s * xz[:, 1], "lr": s * xz[:, 0] + c * xz[:, 1]}
    result = {"session": Path(session).name, "heading_deg": math.degrees(heading),
              "prior_fb_gain_m_s_per_rc": FIT_GAIN}
    for name, column in (("lr", 1), ("fb", 2)):
        gains, residuals = [], []
        for pre in PRE_S:
            m = (t >= ack - pre) & (t <= end + POST_S)
            tt = t[m] - ack
            for order in ORDERS:
                for tau in TAUS_S:
                    for delay in DELAYS_S:
                        x = np.column_stack([tt ** k for k in range(order + 1)]
                                            + [response(t[m], rc[:, 0], rc[:, column], tau, delay)])
                        coef, *_ = np.linalg.lstsq(x, body[name][m], rcond=None)
                        gains.append(coef[-1])
                        residuals.append(float(np.sqrt(np.mean((body[name][m] - x @ coef) ** 2))))
        best = min(residuals)
        kept = [g for g, r in zip(gains, residuals) if r <= RESIDUAL_RATIO * best + RESIDUAL_FLOOR_M]
        low, high = float(min(kept)), float(max(kept))
        result[name] = dict(commands=sorted(set(rc[:, column].astype(int).tolist())),
                            gain_min_m_s_per_rc=low, gain_max_m_s_per_rc=high,
                            width_vs_fb_fit=(high - low) / FIT_GAIN,
                            max_abs_vs_fb_fit=max(abs(low), abs(high)) / FIT_GAIN,
                            residual_rms_best_m=best, fits_kept=len(kept), fits=len(gains))
    result["limitations"] = ["One heading and one disturbance realisation per trial.",
                             "Bounds are model-grid spreads, not statistical confidence intervals.",
                             "A bounded near-zero gain can also be a coincident disturbance change."]
    return result


def main(argv=None):
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("sessions", type=Path, nargs="+")
    args = parser.parse_args(argv)
    print(json.dumps([bounds(s) for s in args.sessions], indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

"""Offline identification of a single isolated RC pulse from recorded poses."""

import argparse
import csv
import json
import math
from pathlib import Path

import numpy as np

CHANNELS = ("lr", "fb", "ud", "yaw")
TAU_GRID_S = np.arange(1, 51)*0.05  # this aircraft measured 1.3 s on 15 Dec
FIELDS = tuple(f"rc_{name}" for name in CHANNELS)


def _rows(path):
    with Path(path).open(encoding="utf-8-sig", newline="") as stream:
        return list(csv.DictReader(stream))


def inspect_legacy(path):
    """Legacy step logs contain callback times, not a complete dispatch timeline."""
    rows = _rows(path)
    commands = [r for r in rows if r.get("rc_dispatch") == "completed"]
    return dict(file=str(path), rows=len(rows), completed_calls=len(commands),
                identifiable=False, reason="missing independent dispatch timestamps and isolated pulse record")


def _command_pulse(rows):
    if len(rows) < 3 or any(r.get("rc_dispatch") != "completed" for r in rows):
        raise ValueError("Complete successful SDK call records are required (not delivery ACKs).")
    times = np.array([float(r["dispatch_monotonic_seconds"]) for r in rows])
    rc = np.array([[int(r[k]) for k in FIELDS] for r in rows])
    if "completed_monotonic_seconds" in rows[0]:
        ends = np.array([float(r["completed_monotonic_seconds"]) for r in rows])
        if (not np.isfinite(ends).all() or np.any(ends < times)
                or np.any(ends[:-1] > times[1:])):
            raise ValueError("Invalid or overlapping SDK calls.")
    if (not np.isfinite(times).all() or np.any(np.diff(times) <= 0)
            or np.any(np.diff(times) > 0.075) or np.any(rc < -100) or np.any(rc > 100)):
        raise ValueError("Invalid, unordered or discontinuous command log.")
    active = np.flatnonzero(np.any(rc != 0, axis=1))
    if not len(active) or active[0] == 0 or active[-1] == len(rc) - 1:
        raise ValueError("Need one isolated nonzero pulse surrounded by logged neutral commands.")
    first, last = active[0], active[-1]
    command = rc[first]
    if (np.count_nonzero(command) != 1 or len(active) != last-first+1
            or not np.all(rc[first:last+1] == command)):
        raise ValueError("Use one constant isolated channel pulse per trial.")
    axis = int(np.flatnonzero(command)[0])
    return times, float(times[first]), float(times[last+1]), axis, int(command[axis])


def _poses(rows, source_clock):
    if len(rows) < 20:
        raise ValueError("Insufficient pose samples.")
    if len({(r["rigid_body_id"], r["session_generation"]) for r in rows}) != 1:
        raise ValueError("One rigid body and one stream session required.")
    if any(r["tracking_valid"] != "1" or r["reported_tracking_valid"] != "1" for r in rows):
        raise ValueError("Invalid tracking in trial; do not interpolate over loss.")
    frame = np.array([int(r["frame_number"]) for r in rows])
    receive = np.array([float(r["received_monotonic_seconds"]) for r in rows])
    if not np.isfinite(receive).all() or np.any(np.diff(receive) < 0):
        raise ValueError("Invalid receive timestamps.")
    offset = None
    if source_clock:
        source = np.array([float(r["source_timestamp_seconds"]) for r in rows])
        offset = float(np.median(receive-source))
        times = source + offset
    else:
        times = receive
    if (not np.isfinite(times).all() or np.any(np.diff(times) <= 0)
            or np.any(np.diff(times) > 0.1) or np.any(np.diff(frame) <= 0)):
        raise ValueError("Pose clock must be strictly increasing and continuous; inspect source-clock option.")
    xyz = np.array([[float(r[k]) for k in ("x_m", "y_m", "z_m")] for r in rows])
    q = np.array([[float(r[k]) for k in ("qx", "qy", "qz", "qw")] for r in rows])
    norm = np.linalg.norm(q, axis=1)
    if not np.isfinite(xyz).all() or not np.isfinite(q).all() or np.any(norm < 1e-9) or not np.isfinite(norm).all():
        raise ValueError("Invalid pose coordinates or quaternion.")
    x, y, z, w = (q / norm[:, None]).T
    fx, fz = 1-2*(y*y+z*z), 2*(x*z-w*y)
    if np.any(np.hypot(fx, fz) < 1e-6):
        raise ValueError("Cannot determine projected +X heading.")
    yaw = np.unwrap(np.arctan2(-fz, fx))
    return times, xyz, yaw, offset


def _step_integral(t, tau):
    positive = np.maximum(t, 0.)
    return positive + tau*np.expm1(-positive/tau)


def _fit(t, observations, start, stop, amplitude):
    """Grid search delay/tau; solve drift, initial position and gain linearly."""
    fits = []
    for delay in np.arange(21)*0.025:
        for tau in TAU_GRID_S:
            h = amplitude*(_step_integral(t-start-delay, tau)-_step_integral(t-stop-delay, tau))
            X = np.column_stack((np.ones(len(t)), t, h))
            coef, _, rank, _ = np.linalg.lstsq(X, observations, rcond=None)
            if rank != 3:
                continue
            residual = observations-X@coef
            loss = float(np.mean(np.sum(residual**2, axis=1)))
            fits.append((loss, float(delay), float(tau), coef, h))
    if not fits:
        raise ValueError("Rank-deficient identification data.")
    loss, delay, tau, coef, h = min(fits, key=lambda row: row[0])
    baseline = np.column_stack((np.ones(len(t)), t))
    drift_only = observations-baseline@np.linalg.lstsq(baseline, observations, rcond=None)[0]
    null_loss = float(np.mean(np.sum(drift_only**2, axis=1)))
    signal = float(np.max(np.linalg.norm(h[:, None]*coef[2], axis=1)))
    near = [f for f in fits if f[0] <= loss*1.10+1e-15]
    return dict(delay_s=delay, tau_s=tau, gain=coef[2].tolist(), drift=coef[1].tolist(),
                rmse=math.sqrt(loss), response_displacement=signal,
                improvement_over_drift=1-loss/null_loss if null_loss > 0 else 0.,
                near_delay_s=[min(f[1] for f in near), max(f[1] for f in near)],
                near_tau_s=[min(f[2] for f in near), max(f[2] for f in near)])


def identify(pose_csv, command_csv, *, source_clock=False):
    """Fit an effective first-order response; never write controller calibration."""
    folder = Path(command_csv).parent
    metadata = folder / "recording.json"
    if metadata.exists():
        record = json.loads(metadata.read_text(encoding="utf-8"))
        if record.get("status") != "recorded" or Path(pose_csv).parent.resolve() != folder.resolve():
            raise ValueError("Require one completed calibration recording.")
    commands, start, stop, axis, amplitude = _command_pulse(_rows(command_csv))
    times, xyz, yaw, offset = _poses(_rows(pose_csv), source_clock)
    # Trim to coverage by recorded SDK calls; no assumption outside their range.
    mask = (times >= commands[0]) & (times <= commands[-1])
    times, xyz, yaw = times[mask], xyz[mask], yaw[mask]
    if (len(times) < 20 or start-times[0] < 0.5 or times[-1]-stop < 0.5
            or stop-start < 0.15):
        raise ValueError("Need at least 0.5 s of neutral observations on both sides and 0.15 s of pulse data.")
    pre = times < start
    heading = float(np.median(yaw[pre]))
    if axis != 3 and np.max(np.abs(yaw-heading)) > math.radians(5):
        raise ValueError("Heading varied by more than 5 degrees; fixed body-frame fit is not appropriate.")
    xyz = xyz-xyz[0]
    if axis == 3:
        observations = np.degrees(yaw-yaw[0])[:, None]
        units = ["deg/s/RC"]
    else:
        c, s = math.cos(heading), math.sin(heading)
        observations = np.column_stack((c*xyz[:,0]-s*xyz[:,2], xyz[:,1], s*xyz[:,0]+c*xyz[:,2]))
        units = ["m/s/RC"]*3
    t = times-times[0]
    result = _fit(t, observations, start-times[0], stop-times[0], amplitude)
    pre_design = np.column_stack((np.ones(np.count_nonzero(pre)), t[pre]))
    pre_coef = np.linalg.lstsq(pre_design, observations[pre], rcond=None)[0]
    noise = float(np.sqrt(np.mean(np.sum((observations[pre]-pre_design@pre_coef)**2, axis=1))))
    warnings = []
    if result["response_displacement"] < max(5*noise, 0.1 if axis == 3 else 0.002):
        warnings.append("response too small relative to baseline noise")
    if result["improvement_over_drift"] < 0.5:
        warnings.append("model does not explain enough beyond constant drift")
    if result["delay_s"] in (0., 0.5) or result["tau_s"] in (TAU_GRID_S[0], TAU_GRID_S[-1]):
        warnings.append("optimum on search-grid boundary")
    if result["near_delay_s"][1]-result["near_delay_s"][0] > 0.10 or result["near_tau_s"][1]-result["near_tau_s"][0] > 0.25:
        warnings.append("delay or time constant weakly constrained")
    if np.linalg.norm(pre_coef[1]-result["drift"]) > max(0.1*np.linalg.norm(np.array(result["gain"])*amplitude), 0.5 if axis == 3 else 0.005):
        warnings.append("fitted drift differs from pre-pulse drift")
    return dict(channel=CHANNELS[axis], amplitude_rc=amplitude, pulse_seconds=stop-start,
                samples=len(times), output_axes=["yaw"] if axis == 3 else ["x_body", "y_world", "z_body"],
                gain_units=units, heading_deg=math.degrees(heading), pre_noise=noise,
                pre_drift=pre_coef[1].tolist(), source_to_host_offset_s=offset,
                status="review_required" if warnings else "candidate_only", warnings=warnings,
                **result)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    sub = parser.add_subparsers(dest="mode", required=True)
    fit = sub.add_parser("fit")
    fit.add_argument("pose_csv", type=Path)
    fit.add_argument("command_csv", type=Path)
    fit.add_argument("output", type=Path)
    fit.add_argument("--source-clock", action="store_true")
    legacy = sub.add_parser("inspect-legacy")
    legacy.add_argument("files", nargs="+", type=Path)
    args = parser.parse_args()
    if args.mode == "inspect-legacy":
        print(json.dumps([inspect_legacy(p) for p in args.files], indent=2))
        return
    try:
        result = identify(args.pose_csv, args.command_csv, source_clock=args.source_clock)
    except (ValueError, KeyError) as exc:
        parser.error(str(exc))
    with args.output.open("x", encoding="utf-8") as stream:
        json.dump(result, stream, indent=2, allow_nan=False)
        stream.write("\n")
    print(json.dumps(result, indent=2, allow_nan=False))


if __name__ == "__main__":
    main()

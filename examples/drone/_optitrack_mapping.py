"""Fit and persist a horizontal response from separately landed SDK trials."""

import json
import math
from pathlib import Path
from statistics import median
from tempfile import NamedTemporaryFile

from drone_capture.flight.optitrack_hold import _validate_horizontal_response
from drone_capture.config import load_optitrack_config, load_wifi_config
from drone_capture.trajectory import _angle_delta


TRIAL_KEYS = tuple((heading, axis, sign) for heading in (1, 2)
                   for axis in ("fb", "lr") for sign in (1, -1))
REPETITIONS = 3


def mapping_location(config):
    tracker = load_optitrack_config(config)
    ssid = load_wifi_config(config).get("ssid")
    if not ssid:
        raise ValueError("Za kalibracijo nastavi wifi.ssid in omogoči Wi-Fi v config.yaml.")
    identity = {"ssid": ssid, "body": tracker["rigid_body_id"], "server": tracker["server_address"]}
    return config.parent / "data" / "optitrack_calibration", identity


def fit_mapping(trials):
    """Require repeated, directionally consistent fits at two distinct headings."""
    groups = {key: [] for key in TRIAL_KEYS}
    for trial in trials:
        axis = trial["channel"]
        sign = 1 if trial["amplitude_rc"] > 0 else -1
        groups[trial["heading_group"], axis, sign].append(trial)
    if any(len(group) < REPETITIONS for group in groups.values()):
        return None

    headings = {}
    for group in (1, 2):
        angles = [trial["heading_deg"] for key, items in groups.items() if key[0] == group
                  for trial in items]
        headings[group] = angles[0]
        if any(abs(_angle_delta(angle, angles[0])) > 15 for angle in angles):
            raise ValueError("Začetni zasuk znotraj skupine odstopa za več kot 15°.")
    separation = abs(_angle_delta(headings[1], headings[2]))
    if not 60 <= separation <= 120:
        raise ValueError("Skupini morata imeti približno 90° razlike v začetnem zasuku.")

    columns = []
    for axis in ("lr", "fb"):
        vectors = [(trial["gain"][0], trial["gain"][2])
                   for key, items in groups.items() if key[1] == axis for trial in items]
        x, z = (median(values) for values in zip(*vectors))
        length = math.hypot(x, z)
        if not math.isfinite(length) or length == 0:
            raise ValueError(f"Odziv {axis.upper()} ni razločljiv.")
        for vx, vz in vectors:
            gain = math.hypot(vx, vz)
            aligned = vx * x + vz * z >= math.cos(math.radians(25)) * gain * length
            if not (0.5 * length <= gain <= 2 * length and aligned):
                raise ValueError(f"Odzivi {axis.upper()} niso skladni med ponovitvami in smermi.")
        columns.append((x, z))
    _validate_horizontal_response(columns)
    return tuple(columns)


def save_mapping(path, identity, response):
    temp = None
    try:
        with NamedTemporaryFile(mode="w", encoding="utf-8", dir=path.parent, delete=False) as stream:
            temp = Path(stream.name)
            json.dump({"version": 1, "identity": identity, "lr": response[0], "fb": response[1]},
                      stream, indent=2, allow_nan=False)
        temp.replace(path)
    finally:
        if temp is not None:
            temp.unlink(missing_ok=True)


def load_mapping(config):
    folder, identity = mapping_location(config)
    path = folder / "mapping.json"
    if not path.is_file():
        raise ValueError("Najprej dokončaj kalibracijo LR in FB v meniju Meritve.")
    data = json.loads(path.read_text(encoding="utf-8"))
    if data["version"] != 1 or data["identity"] != identity:
        raise ValueError("Preslikava pripada drugi nastavitvi Tella ali OptiTracka.")
    response = tuple(tuple(float(value) for value in data[axis]) for axis in ("lr", "fb"))
    _validate_horizontal_response(response)
    return response

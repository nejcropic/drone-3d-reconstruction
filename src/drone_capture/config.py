"""Shared YAML configuration for the example scripts."""

from pathlib import Path
import math

import yaml
from .validation import (validate_capture_count, validate_capture_interval,
                         validate_capture_mode, validate_optitrack_settings, validate_photo_quality,
                         validate_video_readiness)


def _read_config(path: Path) -> dict:
    with path.open(encoding="utf-8") as stream:
        config = yaml.safe_load(stream)
    if not isinstance(config, dict):
        raise ValueError("config.yaml mora vsebovati slovar nastavitev.")
    return config


def _required_section(path: Path, name: str) -> dict:
    section = _read_config(path).get(name)
    if not isinstance(section, dict):
        raise ValueError(f"config.yaml mora vsebovati slovar '{name}'.")
    return section


def load_drone_config(path: Path) -> dict:
    drone = _required_section(path, "drone")
    host = drone.get("host")
    battery = drone.get("min_baterry")
    quality = drone.get("camera_quality", 1)
    if not isinstance(host, str) or not host.strip():
        raise ValueError("drone.host mora biti neprazen niz.")
    if type(battery) is not int or not 1 <= battery <= 100:
        raise ValueError("drone.min_baterry mora biti celo število od 1 do 100.")
    if type(quality) is not int or not 1 <= quality <= 5:
        raise ValueError("drone.camera_quality mora biti celo število od 1 do 5.")
    photo_quality = drone.get("photo_quality", "high")
    if not isinstance(photo_quality, str):
        raise ValueError("drone.photo_quality mora biti 'high' ali 'low'.")
    validate_photo_quality(photo_quality)
    return {"host": host.strip(), "min_battery": battery, "camera_quality": quality,
            "photo_quality": photo_quality}


def load_capture_config(path: Path) -> dict:
    """Load mode and series settings without passing them to TelloDriver."""
    capture = _required_section(path, "capture")
    mode = capture.get("mode")
    validate_capture_mode(mode)
    count = capture.get("count")
    validate_capture_count(count)
    interval = capture.get("interval_seconds")
    validate_capture_interval(interval)
    delay = capture.get("post_transfer_delay_seconds", 0.0)
    validate_capture_interval(delay)
    write_mode = capture.get("write_mode", "inline")
    if write_mode not in ("inline", "background"):
        raise ValueError("capture.write_mode mora biti inline ali background.")
    warmup = capture.get("warmup_seconds", 2.0)
    readiness_timeout = capture.get("readiness_timeout_seconds", 20.0)
    if mode == "video_frame":
        validate_video_readiness(warmup, readiness_timeout)
    return {"mode": mode, "count": count, "interval_seconds": interval, "write_mode": write_mode,
            "post_transfer_delay_seconds": delay,
            "warmup_seconds": warmup, "readiness_timeout_seconds": readiness_timeout}


def load_wifi_config(path: Path) -> dict:
    config = _read_config(path)
    settings = config.get("wifi", {})
    if not isinstance(settings, dict) or type(settings.get("enabled", False)) is not bool:
        raise ValueError("wifi mora biti slovar, enabled pa true ali false.")
    if not settings.get("enabled", False):
        return {"enabled": False}
    ssid = settings.get("ssid")
    profile = settings.get("profile", ssid)
    timeout = settings.get("timeout_seconds", 20)
    if not isinstance(ssid, str) or not ssid or not isinstance(profile, str) or not profile:
        raise ValueError("wifi.ssid in wifi.profile morata biti neprazna niza.")
    if type(timeout) not in (int, float) or not math.isfinite(timeout) or timeout <= 0:
        raise ValueError("wifi.timeout_seconds mora biti pozitivno končno število.")
    return {**settings, "timeout_seconds": timeout,
            "drone_host": config.get("drone", {}).get("host", "192.168.10.1")}


def load_optitrack_config(path: Path) -> dict:
    """Load only the address, transport, rigid-body, and freshness options supported by NatNetClient."""
    settings = _required_section(path, "optitrack")

    defaults = {
        "server_address": "127.0.0.1",
        "client_address": "127.0.0.1",
        "command_port": 1510,
        "data_port": 1511,
        "multicast_address": "239.255.42.99",
        "use_multicast": False,
        "rigid_body_id": 1,
        "connect_timeout_seconds": 5.0,
        "stale_after_seconds": 0.1,
    }
    options = {name: settings.get(name, default) for name, default in defaults.items()}
    try:
        validate_optitrack_settings(options)
    except ValueError as exc:
        raise ValueError(f"optitrack.{exc}") from exc
    for name in ("connect_timeout_seconds", "stale_after_seconds"):
        options[name] = float(options[name])
    return options

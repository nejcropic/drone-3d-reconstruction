"""Validate flight durations, capture settings, and OptiTrack settings."""

import ipaddress
import math


def validate_duration(seconds: float) -> None:
    if not math.isfinite(seconds) or not 0 < seconds <= 10:
        raise ValueError("Trajanje mora biti končno število v intervalu (0, 10] s.")


def validate_capture_mode(mode: str) -> None:
    if mode not in ("photo", "video_frame"):
        raise ValueError("capture.mode mora biti 'photo' ali 'video_frame'.")


def validate_photo_quality(quality: str) -> None:
    if quality not in ("high", "low"):
        raise ValueError("photo_quality mora biti 'high' ali 'low'.")


def validate_capture_count(count: int) -> None:
    if type(count) is not int or count < 1:
        raise ValueError("capture.count mora biti pozitivno celo število.")


def validate_capture_interval(interval_seconds: float) -> None:
    if (type(interval_seconds) not in (int, float)
            or not math.isfinite(interval_seconds) or interval_seconds < 0):
        raise ValueError("capture.interval_seconds mora biti končno nenegativno število.")


def validate_capture_timeout(timeout_seconds: float) -> None:
    if (type(timeout_seconds) not in (int, float)
            or not math.isfinite(timeout_seconds) or timeout_seconds <= 0):
        raise ValueError("Timeout zajema mora biti pozitivno končno število.")


def validate_video_readiness(warmup_seconds: float, timeout_seconds: float) -> None:
    if (type(warmup_seconds) not in (int, float) or not math.isfinite(warmup_seconds)
            or warmup_seconds < 0):
        raise ValueError("capture.warmup_seconds mora biti končno nenegativno število.")
    validate_capture_timeout(timeout_seconds)
    if timeout_seconds <= warmup_seconds:
        raise ValueError("capture.readiness_timeout_seconds mora biti večji od warmup_seconds.")


def validate_optitrack_settings(settings: dict) -> None:
    for name in ("server_address", "client_address", "multicast_address"):
        if not isinstance(settings[name], str):
            raise ValueError(f"{name} mora biti IPv4 niz.")
        try:
            address = ipaddress.ip_address(settings[name])
        except ValueError as exc:
            raise ValueError(f"{name} mora biti veljaven IPv4 naslov.") from exc
        if address.version != 4:
            raise ValueError(f"{name} mora biti veljaven IPv4 naslov.")
    if not ipaddress.ip_address(settings["multicast_address"]).is_multicast:
        raise ValueError("multicast_address mora biti multicast IPv4 naslov.")
    if type(settings["use_multicast"]) is not bool:
        raise ValueError("use_multicast mora biti bool.")
    for name in ("command_port", "data_port"):
        value = settings[name]
        if type(value) is not int or not 1 <= value <= 65535:
            raise ValueError(f"{name} mora biti celo število 1..65535.")
    if settings["command_port"] == settings["data_port"]:
        raise ValueError("command_port in data_port morata biti različna.")
    rigid_body_id = settings["rigid_body_id"]
    if type(rigid_body_id) is not int or not 0 <= rigid_body_id <= 0xFFFFFFFF:
        raise ValueError("rigid_body_id mora biti celo število 0..4294967295.")
    for name in ("connect_timeout_seconds", "stale_after_seconds"):
        value = settings[name]
        if type(value) not in (int, float) or not math.isfinite(value) or value <= 0:
            raise ValueError(f"{name} mora biti pozitivno končno število.")

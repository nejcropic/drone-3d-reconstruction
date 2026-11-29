"""Capture records, image statistics, OptiTrack samples, and validated RC commands."""

from dataclasses import dataclass
from enum import StrEnum
from pathlib import Path


CaptureMode = str


@dataclass(frozen=True)
class CaptureMetadata:
    """Normalized row from current or legacy capture CSV metadata."""

    mode: CaptureMode
    photo_quality: str
    filename: str
    width: int | None
    height: int | None
    byte_size: int
    requested_at: str | None
    duration_seconds: float | None
    duration_basis: str


@dataclass(frozen=True)
class CaptureSession:
    """One folder and its normalized metadata; never combines directories."""

    folder: Path
    metadata_path: Path
    records: tuple[CaptureMetadata, ...]
    missing_files: tuple[str, ...] = ()


@dataclass(frozen=True)
class CaptureResult:
    mode: CaptureMode
    requested_photo_quality: str
    filename: str
    requested_at: str
    capture_duration_seconds: float
    duration_basis: str
    width: int
    height: int
    size_bytes: int
    warmup_duration_seconds: float | None = None
    series_capture_duration_seconds: float | None = None


@dataclass(frozen=True)
class ImageIndicators:
    contrast: float
    edge_response: float


@dataclass(frozen=True)
class SessionStatistics:
    mode: CaptureMode
    photo_quality: str
    duration_basis: str
    count: int
    dimensions: tuple[str, ...]
    median_bytes: float
    byte_range: tuple[int, int]
    median_duration_seconds: float
    duration_range_seconds: tuple[float, float]
    median_contrast: float
    contrast_range: tuple[float, float]
    median_edge_response: float
    edge_response_range: tuple[float, float]


class OptiTrackSampleState(StrEnum):
    NO_DATA = "no_data"
    TRACKING_INVALID = "tracking_invalid"
    STALE = "stale"
    VALID = "valid"


@dataclass(frozen=True)
class OptiTrackMeasurement:
    """Raw Motive rigid-body pose; world position is metres, quaternion is xyzw."""

    rigid_body_id: int
    frame_number: int
    x_m: float | None
    y_m: float | None
    z_m: float | None
    qx: float | None
    qy: float | None
    qz: float | None
    qw: float | None
    tracking_valid: bool
    reported_tracking_valid: bool
    source_timestamp_seconds: float | None
    received_monotonic_seconds: float
    session_generation: int
    invalid_reason: str | None = None

    @property
    def position_m(self) -> tuple[float, float, float] | None:
        if self.x_m is None or self.y_m is None or self.z_m is None:
            return None
        return self.x_m, self.y_m, self.z_m

    @property
    def quaternion_xyzw(self) -> tuple[float, float, float, float] | None:
        if any(value is None for value in (self.qx, self.qy, self.qz, self.qw)):
            return None
        return self.qx, self.qy, self.qz, self.qw


@dataclass(frozen=True)
class OptiTrackSnapshot:
    state: OptiTrackSampleState
    measurement: OptiTrackMeasurement | None
    age_seconds: float | None
    generation: int


@dataclass(frozen=True)
class RC:
    """SDK units: +right, +forward, +up, +clockwise; not metres/second."""

    lr: int = 0
    fb: int = 0
    ud: int = 0
    yaw: int = 0

    def __post_init__(self):
        if any(type(v) is not int or not -100 <= v <= 100 for v in self.channels):
            raise ValueError("RC kanali morajo biti cela števila od -100 do 100.")

    @property
    def channels(self) -> tuple[int, int, int, int]:
        return self.lr, self.fb, self.ud, self.yaw


__all__ = ["CaptureMetadata", "CaptureMode", "CaptureResult", "CaptureSession",
           "ImageIndicators", "OptiTrackMeasurement", "OptiTrackSampleState",
           "OptiTrackSnapshot", "RC", "SessionStatistics"]

"""Validated body-frame RC commands and bounded test durations."""

from dataclasses import dataclass
import math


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


def validate_duration(seconds: float) -> None:
    if not math.isfinite(seconds) or not 0 < seconds <= 10:
        raise ValueError("Trajanje mora biti končno število v intervalu (0, 10] s.")

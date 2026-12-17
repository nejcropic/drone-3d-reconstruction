"""SDK probe checks and passive telemetry freshness for DJITelloPy 2.5.0."""

from dataclasses import dataclass
import math

PROBE_TIMEOUT = 0.5


def command_ack(response: str) -> None:
    if not isinstance(response, str) or response.strip().lower() != "ok":
        raise RuntimeError("SDK command mode not acknowledged.")


def battery_percent(response: str) -> int:
    if not response.isascii() or not response.isdecimal() or not 0 <= int(response) <= 100:
        raise RuntimeError("Invalid SDK battery response.")
    return int(response)


@dataclass(frozen=True)
class TelemetryStatus:
    age_upper_bound_seconds: float | None
    battery_percent: int | None
    fresh: bool
    # The parsed state packet itself; DJITelloPy replaces, never mutates, it.
    state: dict | None = None


class TelemetryMonitor:
    """Detect replacement of the cached dictionary, not changes in its values.

    DJITelloPy 2.5.0 creates a new dictionary for every received state packet.
    The first observation cannot prove freshness. Between two polls a new
    packet must have arrived no earlier than the previous poll. Keep a strong
    reference to the dictionary so Python cannot reuse its identity.
    """

    def __init__(self):
        self._previous = None
        self._last_poll = None
        self._not_before = None

    def observe(self, state, now, *, max_age_seconds=0.35, completed_at=None):
        if completed_at is None:
            completed_at = now
        if (not math.isfinite(now) or not math.isfinite(max_age_seconds)
                or max_age_seconds <= 0 or not math.isfinite(completed_at) or completed_at < now):
            raise ValueError("Invalid telemetry time or age limit.")
        if self._last_poll is not None and now < self._last_poll:
            raise ValueError("Telemetry clock moved backwards.")
        battery = state.get("bat") if isinstance(state, dict) else None
        valid = type(battery) is int and 0 <= battery <= 100
        if not valid:
            self._not_before = None
        elif state is not self._previous:
            self._not_before = self._last_poll
        self._previous = state
        self._last_poll = now
        age = None if self._not_before is None else completed_at - self._not_before
        return TelemetryStatus(age, battery if valid else None,
                               valid and age is not None and age <= max_age_seconds,
                               state if valid else None)

"""Shared pure horizontal hold math; no hardware imports."""
from __future__ import annotations

import math
from dataclasses import dataclass

NOSE_AXIS = "-Z"
RC_LIMIT = 4
KP = 20.0  # RC / m; preliminary, deliberately below the old inverse model
KD = 8.0   # RC / (m/s)
BASELINE_S = 2.0
HOLD_S = 4.0
HARD_RADIUS = 0.50
# LAND request to touchdown on 17 Dec 2026: 2.49 s from 0.75 m and 2.52 s from
# 0.77 m; descent began 0.6-0.7 s after LAND at 0.39-0.40 m/s mean
# (docs/context/DYNAMICS_2026-12-17.md). Conservative linear fit in height.
LAND_ONSET_S = 0.7
LAND_DESCENT_M_S = 0.38
# Descent doubled the drift speed: touchdowns missed the constant-velocity
# extrapolation by 6.2 and 9.8 cm. Margin 0.5*a*T^2 covers both; not a bound.
LAND_DRIFT_ACCEL_M_S2 = 0.03
Y_BOUNDS = (0.35, 1.50)
# Provisional first-order fit of one FB+10 pulse on 15 Dec 2026 (docs/context/LAB_2026-12-15.md):
# gain [m/s per RC], lag [s], dead time [s].
FIT_GAIN = 0.0129447
FIT_TAU = 1.2966
FIT_DELAY = 0.2869


@dataclass(frozen=True)
class HoldSettings:
    kp: float = KP
    kd: float = KD
    rc_limit: int = RC_LIMIT
    baseline_s: float = BASELINE_S

    def __post_init__(self):
        if not (math.isfinite(self.kp) and 0 <= self.kp <= KP):
            raise ValueError(f"kp must be between 0 and {KP}")
        if not (math.isfinite(self.kd) and 0 <= self.kd <= KD):
            raise ValueError(f"kd must be between 0 and {KD}")
        if type(self.rc_limit) is not int or not 1 <= self.rc_limit <= RC_LIMIT:
            raise ValueError(f"rc-limit must be an integer between 1 and {RC_LIMIT}")
        if not (math.isfinite(self.baseline_s) and 0 <= self.baseline_s <= BASELINE_S):
            raise ValueError(f"baseline-s must be between 0 and {BASELINE_S}")

    def duration(self, baseline_only):
        if baseline_only:
            if self.baseline_s == 0:
                raise ValueError("baseline-only needs a positive baseline duration")
            return self.baseline_s
        return self.baseline_s + HOLD_S

    def active(self, elapsed, baseline_only):
        return not baseline_only and elapsed >= self.baseline_s


def horizontal_rc(error, velocity, yaw_deg, settings=HoldSettings()):
    """World XZ error/velocity -> (LR, FB), +X forward/+Z right at yaw 0."""
    if not all(map(math.isfinite, (*error, *velocity, yaw_deg))):
        raise ValueError("Nonfinite controller input")
    wx, wz = (settings.kp * e - settings.kd * v for e, v in zip(error, velocity))
    c, s = math.cos(math.radians(yaw_deg)), math.sin(math.radians(yaw_deg))
    fb, lr = c * wx - s * wz, s * wx + c * wz
    scale = max(1.0, abs(lr) / settings.rc_limit, abs(fb) / settings.rc_limit)
    return round(lr / scale), round(fb / scale)


@dataclass
class Velocity:
    last: tuple[float, float] | None = None
    stamp: float | None = None
    value: tuple[float, float] = (0.0, 0.0)

    def update(self, xz, stamp):
        if self.stamp is not None:
            dt = stamp - self.stamp
            if dt < 0:
                raise ValueError("Pose clock regressed")
            if dt == 0:
                return self.value
            self.value = tuple(v + (p - q - dt * v) / (0.2 + dt)
                               for p, q, v in zip(xz, self.last, self.value))
        self.last, self.stamp = xz, stamp
        return self.value


def land_travel_s(height_m):
    """Time from a LAND request to touchdown from a launch-relative height."""
    if not math.isfinite(height_m):
        raise ValueError("Nonfinite height")
    return LAND_ONSET_S + max(0.0, height_m) / LAND_DESCENT_M_S


def projected_touchdown_offset(offset_xz, velocity_xz, height_m):
    """Launch XZ distance at touchdown if LAND were requested now; not a stopping distance."""
    if not all(map(math.isfinite, (*offset_xz, *velocity_xz))):
        raise ValueError("Nonfinite projection input")
    t = land_travel_s(height_m)
    return (math.hypot(offset_xz[0] + t * velocity_xz[0], offset_xz[1] + t * velocity_xz[1])
            + 0.5 * LAND_DRIFT_ACCEL_M_S2 * t * t)


def check_volume(position, ground, *, ascending=False):
    if not all(map(math.isfinite, (*position, *ground))):
        raise RuntimeError("Nonfinite laboratory position")
    if math.hypot(position[0] - ground[0], position[2] - ground[2]) >= HARD_RADIUS:
        raise RuntimeError("Horizontal laboratory boundary reached")
    # During ascent the aircraft starts on the floor, below the flight band.
    lower = -0.02 if ascending else Y_BOUNDS[0]
    if not lower < position[1] - ground[1] < Y_BOUNDS[1]:
        raise RuntimeError("Laboratory height boundary reached")

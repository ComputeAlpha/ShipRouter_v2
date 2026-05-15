"""
Vessel Kinematic Model
Simple unicycle-style model used by the DWA local planner.

State:
    (x_m, y_m)    — position in a local ENU-ish frame (meters)
    theta_rad     — heading (rad, 0 = +x_forward, CCW positive)
    v_ms          — forward speed (m/s, >= 0)
    omega_rad     — yaw rate (rad/s, positive = port turn, conventional math)

Rollout (constant v, omega for dt):
    x'     = x + v * cos(theta) * dt
    y'     = y + v * sin(theta) * dt
    theta' = theta + omega * dt

Limits live in config.VESSEL_*; this module only does math.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from ..config import (
    VESSEL_A_MAX_MS2,
    VESSEL_ALPHA_MAX_RAD,
    VESSEL_OMEGA_MAX_RAD,
    VESSEL_SAFETY_RADIUS_M,
    VESSEL_V_MAX_MS,
    VESSEL_V_MIN_MS,
)


@dataclass(frozen=True)
class VesselLimits:
    v_max: float = VESSEL_V_MAX_MS
    v_min: float = VESSEL_V_MIN_MS
    omega_max: float = VESSEL_OMEGA_MAX_RAD
    a_max: float = VESSEL_A_MAX_MS2
    alpha_max: float = VESSEL_ALPHA_MAX_RAD
    safety_radius_m: float = VESSEL_SAFETY_RADIUS_M

    def dynamic_window(
        self,
        v: float,
        omega: float,
        dt: float,
    ) -> tuple[float, float, float, float]:
        """Return (v_lo, v_hi, om_lo, om_hi) reachable in `dt` seconds."""
        v_lo = max(self.v_min, v - self.a_max * dt)
        v_hi = min(self.v_max, v + self.a_max * dt)
        om_lo = max(-self.omega_max, omega - self.alpha_max * dt)
        om_hi = min(self.omega_max, omega + self.alpha_max * dt)
        return v_lo, v_hi, om_lo, om_hi


@dataclass(frozen=True)
class VesselState:
    """Current vessel pose + velocity in the local planner frame."""
    x_m: float = 0.0
    y_m: float = 0.0
    theta_rad: float = 0.0  # heading
    v_ms: float = 0.0
    omega_rad: float = 0.0


def rollout(
    state: VesselState,
    v: float,
    omega: float,
    horizon_s: float,
    dt_s: float,
) -> list[tuple[float, float, float]]:
    """Constant-(v, omega) rollout. Returns list of (x, y, theta) samples
    including the starting state. Length = floor(horizon/dt) + 1."""
    steps = max(1, int(round(horizon_s / dt_s)))
    out: list[tuple[float, float, float]] = []
    x, y, th = state.x_m, state.y_m, state.theta_rad
    out.append((x, y, th))
    for _ in range(steps):
        x += v * math.cos(th) * dt_s
        y += v * math.sin(th) * dt_s
        th = _wrap_pi(th + omega * dt_s)
        out.append((x, y, th))
    return out


def _wrap_pi(a: float) -> float:
    """Wrap angle to (-pi, pi]."""
    while a > math.pi:
        a -= 2 * math.pi
    while a <= -math.pi:
        a += 2 * math.pi
    return a

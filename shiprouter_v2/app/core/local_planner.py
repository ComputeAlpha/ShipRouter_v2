"""
Local Planner — Dynamic Window Approach (DWA)

Reactive obstacle-avoidance layer that sits between the global A* route
(SeaRouter) and the vessel. Each tick:

  1. Read current vessel state (pose + v, omega).
  2. Read the next global waypoint (lat/lon) → translate into vessel-frame
     goal direction.
  3. Read the latest set of detected obstacles in vessel frame (from
     obstacle_projection.estimate_poses_from_detections).
  4. Build the dynamic window of reachable (v, omega) commands.
  5. For each candidate sample, simulate a constant-velocity rollout for
     DWA_HORIZON_S seconds and score:
        score = w_heading   * heading_align(end_pose, goal)
              + w_clearance * min_dist_to_obstacle(trajectory, obstacles)
              + w_velocity  * v
  6. Pick the best candidate. Decision label:
        "follow"  — best command aligns with the straight-line global heading
        "avoid"   — best command is materially off the global heading
        "hold"    — no candidate clears obstacles, or zero-velocity wins

Output is advisory: a recommended (v, omega), a list of trajectory points,
the chosen decision label, the global goal in vessel frame, and the
explored DWA "fan" for visualization.
"""

from __future__ import annotations

import math
from dataclasses import dataclass, field
from typing import Iterable

from .vessel_model import VesselLimits, VesselState, rollout


# ─── Inputs / outputs ────────────────────────────────────────────────────────


@dataclass(frozen=True)
class ObstaclePoint:
    """Vessel-frame obstacle, +x forward, +y starboard."""
    x_forward_m: float
    y_lateral_m: float
    radius_m: float = 0.0  # extra inflation on top of vessel safety radius

    def distance_from(self, x: float, y: float) -> float:
        return math.hypot(x - self.x_forward_m, y - self.y_lateral_m)


@dataclass(frozen=True)
class GoalVesselFrame:
    """Where the planner wants to head, expressed in vessel coords."""
    x_forward_m: float
    y_lateral_m: float

    @property
    def heading_rad(self) -> float:
        return math.atan2(self.y_lateral_m, self.x_forward_m)


@dataclass(frozen=True)
class DWAWeights:
    heading: float
    clearance: float
    velocity: float


@dataclass(frozen=True)
class DWAConfig:
    horizon_s: float
    dt_s: float
    v_samples: int
    omega_samples: int
    weights: DWAWeights
    obstacle_gate_range_m: float


@dataclass
class TrajectoryCandidate:
    v: float
    omega: float
    score: float
    heading_score: float
    clearance_score: float
    velocity_score: float
    min_clearance_m: float
    feasible: bool          # False if it collides with an obstacle
    end_x: float
    end_y: float
    end_theta: float

    def to_dict(self) -> dict:
        return {
            "v": round(self.v, 3),
            "omega": round(self.omega, 4),
            "score": round(self.score, 4),
            "heading_score": round(self.heading_score, 4),
            "clearance_score": round(self.clearance_score, 4),
            "velocity_score": round(self.velocity_score, 4),
            "min_clearance_m": round(self.min_clearance_m, 2),
            "feasible": self.feasible,
            "end_xy": [round(self.end_x, 2), round(self.end_y, 2)],
            "end_theta_deg": round(math.degrees(self.end_theta), 1),
        }


@dataclass
class LocalPlan:
    decision: str                 # "follow" | "avoid" | "hold"
    chosen_v: float
    chosen_omega: float
    trajectory: list[tuple[float, float]]   # (x_forward, y_lateral) in vessel frame
    goal_vessel_frame: tuple[float, float]  # forward, lateral
    obstacles_vessel_frame: list[dict]
    candidates_summary: list[dict]          # decimated for UI; ≤ ~20 items
    num_candidates_evaluated: int
    num_candidates_feasible: int
    min_clearance_m: float
    reason: str = ""

    def to_dict(self) -> dict:
        return {
            "decision": self.decision,
            "chosen": {
                "v_ms": round(self.chosen_v, 3),
                "omega_rad_s": round(self.chosen_omega, 4),
                "omega_deg_s": round(math.degrees(self.chosen_omega), 2),
            },
            "trajectory": [
                [round(p[0], 2), round(p[1], 2)] for p in self.trajectory
            ],
            "goal_vessel_frame": [
                round(self.goal_vessel_frame[0], 2),
                round(self.goal_vessel_frame[1], 2),
            ],
            "obstacles": self.obstacles_vessel_frame,
            "candidates": self.candidates_summary,
            "stats": {
                "evaluated": self.num_candidates_evaluated,
                "feasible": self.num_candidates_feasible,
                "min_clearance_m": round(self.min_clearance_m, 2),
            },
            "reason": self.reason,
        }


# ─── Planner ────────────────────────────────────────────────────────────────


class LocalPlanner:
    """Stateless DWA planner. Call plan() each tick with fresh inputs."""

    def __init__(self, limits: VesselLimits, cfg: DWAConfig):
        self._limits = limits
        self._cfg = cfg

    def plan(
        self,
        state: VesselState,
        goal: GoalVesselFrame,
        obstacles: Iterable[ObstaclePoint],
    ) -> LocalPlan:
        cfg = self._cfg
        limits = self._limits
        obstacle_list = [
            o for o in obstacles
            if math.hypot(o.x_forward_m, o.y_lateral_m) <= cfg.obstacle_gate_range_m
        ]

        v_lo, v_hi, om_lo, om_hi = limits.dynamic_window(
            state.v_ms, state.omega_rad, cfg.horizon_s,
        )

        # Make sure stop-in-place is always sampled (recovery option).
        v_samples = _linspace(v_lo, v_hi, cfg.v_samples)
        if 0.0 not in v_samples and v_lo <= 0.0 <= v_hi:
            v_samples.append(0.0)
            v_samples.sort()
        om_samples = _linspace(om_lo, om_hi, cfg.omega_samples)
        if 0.0 not in om_samples and om_lo <= 0.0 <= om_hi:
            om_samples.append(0.0)
            om_samples.sort()

        # Score each candidate.
        candidates: list[tuple[TrajectoryCandidate, list[tuple[float, float, float]]]] = []
        max_heading = -math.inf
        max_clearance = -math.inf
        max_velocity = -math.inf
        min_heading = math.inf
        min_clearance = math.inf
        min_velocity = math.inf

        for v in v_samples:
            for om in om_samples:
                traj = rollout(state, v, om, cfg.horizon_s, cfg.dt_s)
                end_x, end_y, end_th = traj[-1]
                h_raw = _heading_alignment(end_x, end_y, goal)
                clr, feasible = _min_clearance(
                    traj, obstacle_list, limits.safety_radius_m,
                )
                vel_raw = max(0.0, v)

                max_heading = max(max_heading, h_raw)
                max_clearance = max(max_clearance, clr)
                max_velocity = max(max_velocity, vel_raw)
                min_heading = min(min_heading, h_raw)
                min_clearance = min(min_clearance, clr)
                min_velocity = min(min_velocity, vel_raw)

                cand = TrajectoryCandidate(
                    v=v, omega=om,
                    score=0.0,  # filled below after normalization
                    heading_score=h_raw,
                    clearance_score=clr,
                    velocity_score=vel_raw,
                    min_clearance_m=clr,
                    feasible=feasible,
                    end_x=end_x, end_y=end_y, end_theta=end_th,
                )
                candidates.append((cand, traj))

        # Normalize and fuse the three terms.
        def _norm(x: float, lo: float, hi: float) -> float:
            if hi - lo < 1e-9:
                return 1.0
            return (x - lo) / (hi - lo)

        weights = cfg.weights
        for cand, _ in candidates:
            h = _norm(cand.heading_score, min_heading, max_heading)
            c = _norm(cand.clearance_score, min_clearance, max_clearance)
            v = _norm(cand.velocity_score, min_velocity, max_velocity)
            score = (
                weights.heading * h
                + weights.clearance * c
                + weights.velocity * v
            )
            if not cand.feasible:
                score -= 1e6
            cand.score = score

        # Pick best.
        candidates.sort(key=lambda cp: cp[0].score, reverse=True)
        feasible_count = sum(1 for c, _ in candidates if c.feasible)

        if not candidates:
            return LocalPlan(
                decision="hold",
                chosen_v=0.0,
                chosen_omega=0.0,
                trajectory=[(state.x_m, state.y_m)],
                goal_vessel_frame=(goal.x_forward_m, goal.y_lateral_m),
                obstacles_vessel_frame=[
                    {"x": o.x_forward_m, "y": o.y_lateral_m, "r": o.radius_m}
                    for o in obstacle_list
                ],
                candidates_summary=[],
                num_candidates_evaluated=0,
                num_candidates_feasible=0,
                min_clearance_m=0.0,
                reason="no candidates",
            )

        best_cand, best_traj = candidates[0]

        # Decision label.
        if not best_cand.feasible:
            decision = "hold"
            reason = "all candidates collide"
        elif best_cand.v < 1e-3:
            decision = "hold"
            reason = "best candidate is stop"
        else:
            goal_heading = goal.heading_rad
            cmd_heading = math.atan2(
                best_cand.end_y - state.y_m,
                best_cand.end_x - state.x_m,
            )
            err = abs(_angle_diff(cmd_heading, goal_heading))
            decision = "follow" if err < math.radians(15.0) else "avoid"
            reason = ("on global heading"
                      if decision == "follow"
                      else f"diverging {math.degrees(err):.0f}° to avoid obstacles")

        # Trajectory points for the chosen candidate (drop theta for plotting).
        traj_xy = [(p[0], p[1]) for p in best_traj]

        # Decimate candidates to keep the WS payload small.
        summary = _decimate([c.to_dict() for c, _ in candidates], target=20)

        return LocalPlan(
            decision=decision,
            chosen_v=best_cand.v,
            chosen_omega=best_cand.omega,
            trajectory=traj_xy,
            goal_vessel_frame=(goal.x_forward_m, goal.y_lateral_m),
            obstacles_vessel_frame=[
                {"x": round(o.x_forward_m, 2),
                 "y": round(o.y_lateral_m, 2),
                 "r": round(o.radius_m, 2)}
                for o in obstacle_list
            ],
            candidates_summary=summary,
            num_candidates_evaluated=len(candidates),
            num_candidates_feasible=feasible_count,
            min_clearance_m=best_cand.min_clearance_m,
            reason=reason,
        )


# ─── Helpers ─────────────────────────────────────────────────────────────────


def _linspace(lo: float, hi: float, n: int) -> list[float]:
    if n <= 1 or hi - lo < 1e-9:
        return [lo]
    step = (hi - lo) / (n - 1)
    return [lo + step * i for i in range(n)]


def _heading_alignment(end_x: float, end_y: float, goal: GoalVesselFrame) -> float:
    """Higher = better aligned with the goal direction."""
    g_norm = math.hypot(goal.x_forward_m, goal.y_lateral_m)
    e_norm = math.hypot(end_x, end_y)
    if g_norm < 1e-6 or e_norm < 1e-6:
        return 0.0
    cos_sim = (goal.x_forward_m * end_x + goal.y_lateral_m * end_y) / (g_norm * e_norm)
    return max(-1.0, min(1.0, cos_sim))


def _min_clearance(
    trajectory: list[tuple[float, float, float]],
    obstacles: list[ObstaclePoint],
    safety_radius_m: float,
) -> tuple[float, bool]:
    """Min distance from trajectory to any obstacle (minus safety + obstacle radius).
    Returns (signed_clearance, feasible)."""
    if not obstacles:
        # No obstacles — clearance is a large positive sentinel.
        return (1000.0, True)
    min_clr = math.inf
    for x, y, _ in trajectory:
        for ob in obstacles:
            d = math.hypot(x - ob.x_forward_m, y - ob.y_lateral_m)
            clr = d - (safety_radius_m + ob.radius_m)
            if clr < min_clr:
                min_clr = clr
    return (min_clr, min_clr > 0.0)


def _angle_diff(a: float, b: float) -> float:
    d = (a - b) % (2 * math.pi)
    if d > math.pi:
        d -= 2 * math.pi
    return d


def _decimate(items: list[dict], target: int) -> list[dict]:
    if len(items) <= target:
        return items
    step = len(items) / target
    return [items[int(i * step)] for i in range(target)]

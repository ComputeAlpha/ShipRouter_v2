"""
Local Planner Service
Drives the DWA at LOCAL_PLANNER_HZ. Pulls:
  - vessel pose + velocity from RouterService (GPS + sensor state)
  - next global waypoint from the active SeaRoute
  - latest CV batch (corridor + detections) from CVService

…and produces a LocalPlan that the API/WS layer surfaces to the UI:
  - a short trajectory in vessel + earth frame
  - a decision ("follow" / "avoid" / "hold")
  - obstacle estimates in vessel + earth frame for the radar viz

Stateless w.r.t. planning — every tick recomputes from the latest inputs.
"""

from __future__ import annotations

import asyncio
import logging
import math
from dataclasses import dataclass, field
from datetime import datetime
from typing import Callable, Optional

from ..config import (
    CORRIDOR_NEAR_DISTANCE_M,
    DWA_DT_S,
    DWA_HORIZON_S,
    DWA_OBSTACLE_GATE_RANGE_M,
    DWA_OMEGA_SAMPLES,
    DWA_V_SAMPLES,
    DWA_VIZ_DISTANCE_M,
    DWA_VIZ_MIN_SPEED_MS,
    DWA_W_CLEARANCE,
    DWA_W_HEADING,
    DWA_W_VELOCITY,
    LOCAL_PLANNER_HZ,
    OBSTACLE_MIN_CONFIDENCE,
)
from ..core import (
    CorridorParams,
    DWAConfig,
    DWAWeights,
    GoalVesselFrame,
    LocalPlan,
    LocalPlanner,
    ObstaclePoint,
    VesselLimits,
    VesselState,
    calculate_bearing,
    estimate_poses_from_detections,
    haversine_distance,
    vessel_xy_to_latlon,
)

logger = logging.getLogger(__name__)


@dataclass
class PlannerSnapshot:
    """The full output the service hands to RouterService / WS layer."""
    timestamp: datetime
    has_plan: bool
    decision: str
    plan: Optional[dict] = None              # LocalPlan.to_dict()
    trajectory_latlon: list[list[float]] = field(default_factory=list)
    obstacles_latlon: list[dict] = field(default_factory=list)
    goal_latlon: Optional[dict] = None
    last_error: Optional[str] = None
    tick_count: int = 0
    last_tick_ms: float = 0.0

    def to_dict(self) -> dict:
        return {
            "timestamp": self.timestamp.isoformat(),
            "has_plan": self.has_plan,
            "decision": self.decision,
            "plan": self.plan,
            "trajectory_latlon": self.trajectory_latlon,
            "obstacles_latlon": self.obstacles_latlon,
            "goal_latlon": self.goal_latlon,
            "last_error": self.last_error,
            "tick_count": self.tick_count,
            "last_tick_ms": round(self.last_tick_ms, 2),
        }


# ─── Vessel-state provider type ─────────────────────────────────────────────
# RouterService injects this so the planner stays decoupled from SystemState
# directly. The provider returns a dict with the fields below or None if no
# fix is available yet.
#
#   {
#       "lat":           float | None,
#       "lon":           float | None,
#       "heading_deg":   float | None,  # 0..360, clockwise from north
#       "speed_ms":      float | None,
#       "next_waypoint": {"lat", "lon"} | None,
#       "cv_batch":      dict | None,   # CVBatch.to_dict()
#       "corridor_params": CorridorParams,
#   }


class LocalPlannerService:
    def __init__(
        self,
        state_provider: Callable[[], Optional[dict]],
        hz: float = LOCAL_PLANNER_HZ,
        min_confidence: float = OBSTACLE_MIN_CONFIDENCE,
        max_range_m: float = DWA_OBSTACLE_GATE_RANGE_M,
    ):
        self._provider = state_provider
        self._interval = 1.0 / max(0.1, hz)
        self._min_conf = min_confidence
        self._max_range_m = max_range_m

        self._limits = VesselLimits()
        self._cfg = DWAConfig(
            horizon_s=DWA_HORIZON_S,
            dt_s=DWA_DT_S,
            v_samples=DWA_V_SAMPLES,
            omega_samples=DWA_OMEGA_SAMPLES,
            weights=DWAWeights(
                heading=DWA_W_HEADING,
                clearance=DWA_W_CLEARANCE,
                velocity=DWA_W_VELOCITY,
            ),
            obstacle_gate_range_m=self._max_range_m,
        )
        self._planner = LocalPlanner(self._limits, self._cfg)

        self._snapshot = PlannerSnapshot(
            timestamp=datetime.now(),
            has_plan=False,
            decision="idle",
        )
        self._running = False
        self._task: Optional[asyncio.Task] = None
        self._tick_count = 0

    # ── lifecycle ──────────────────────────────────────────────────────

    def start(self) -> None:
        if self._running:
            return
        self._running = True
        loop = asyncio.get_event_loop()
        self._task = loop.create_task(self._run())
        logger.info(
            f"LocalPlannerService started at {1.0 / self._interval:.1f} Hz"
        )

    async def stop(self) -> None:
        self._running = False
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        logger.info("LocalPlannerService stopped")

    # ── accessors ──────────────────────────────────────────────────────

    def get_snapshot(self) -> PlannerSnapshot:
        return self._snapshot

    def status(self) -> dict:
        return {
            "running": self._running,
            "hz": round(1.0 / self._interval, 1),
            "horizon_s": self._cfg.horizon_s,
            "dt_s": self._cfg.dt_s,
            "v_samples": self._cfg.v_samples,
            "omega_samples": self._cfg.omega_samples,
            "weights": {
                "heading": self._cfg.weights.heading,
                "clearance": self._cfg.weights.clearance,
                "velocity": self._cfg.weights.velocity,
            },
            "limits": {
                "v_max_ms": self._limits.v_max,
                "omega_max_rad_s": self._limits.omega_max,
                "safety_radius_m": self._limits.safety_radius_m,
            },
            "tick_count": self._tick_count,
            "last_decision": self._snapshot.decision,
        }

    # ── inner loop ─────────────────────────────────────────────────────

    async def _run(self) -> None:
        while self._running:
            try:
                await self._tick()
            except Exception as e:
                logger.exception("Local planner tick failed")
                self._snapshot = PlannerSnapshot(
                    timestamp=datetime.now(),
                    has_plan=False,
                    decision="error",
                    last_error=str(e),
                    tick_count=self._tick_count,
                )
            try:
                await asyncio.sleep(self._interval)
            except asyncio.CancelledError:
                break

    async def _tick(self) -> None:
        t0 = asyncio.get_event_loop().time()
        self._tick_count += 1
        snap = self._provider() or {}

        lat = snap.get("lat")
        lon = snap.get("lon")
        heading_deg = snap.get("heading_deg")
        speed_ms = snap.get("speed_ms") or 0.0
        next_wp = snap.get("next_waypoint")
        cv_batch = snap.get("cv_batch")
        corridor_params: Optional[CorridorParams] = snap.get("corridor_params")

        # Need GPS + heading + a waypoint + a CV batch to plan.
        if (
            lat is None
            or lon is None
            or heading_deg is None
            or next_wp is None
            or corridor_params is None
        ):
            self._snapshot = PlannerSnapshot(
                timestamp=datetime.now(),
                has_plan=False,
                decision="idle",
                last_error=None,
                tick_count=self._tick_count,
                last_tick_ms=(asyncio.get_event_loop().time() - t0) * 1000.0,
            )
            return

        # 1. Build the goal in vessel frame.
        goal = self._goal_in_vessel_frame(lat, lon, heading_deg, next_wp)

        # 2. Pull obstacles from the latest CV batch.
        obstacles = self._obstacles_from_batch(cv_batch, corridor_params)

        # 3. Build current vessel state — pose is the origin since we always
        #    plan in the vessel's instantaneous frame.
        state = VesselState(
            x_m=0.0, y_m=0.0,
            theta_rad=0.0,
            v_ms=float(speed_ms),
            omega_rad=0.0,
        )

        # 4. Plan.
        plan: LocalPlan = self._planner.plan(state, goal, obstacles)

        # 5. Project trajectory + obstacles back to earth frame for the map.
        #    The honest DWA rollout is short (HORIZON_S * chosen_v ~= 3 m
        #    when the planner slows to dodge), which is invisible on a marine
        #    map. We replay the chosen (omega) for VIZ_DISTANCE_M at
        #    max(chosen_v, viz_min_speed) so the advisory deflection is
        #    legible at any zoom. The radar still uses the honest rollout.
        viz_traj_vessel = _viz_rollout(
            chosen_v=plan.chosen_v,
            chosen_omega=plan.chosen_omega,
            min_speed=DWA_VIZ_MIN_SPEED_MS,
            distance_m=DWA_VIZ_DISTANCE_M,
            dt_s=DWA_DT_S,
            turn_horizon_s=DWA_HORIZON_S,
        )
        traj_latlon = [
            list(vessel_xy_to_latlon(x, y, lat, lon, heading_deg))
            for x, y in viz_traj_vessel
        ]
        obs_latlon = []
        for o in plan.obstacles_vessel_frame:
            la, lo = vessel_xy_to_latlon(o["x"], o["y"], lat, lon, heading_deg)
            obs_latlon.append({
                "lat": round(la, 6),
                "lon": round(lo, 6),
                "x": o["x"], "y": o["y"], "r": o["r"],
            })
        goal_latlon = {
            "lat": next_wp.get("lat"),
            "lon": next_wp.get("lon"),
            "x_forward_m": round(goal.x_forward_m, 2),
            "y_lateral_m": round(goal.y_lateral_m, 2),
        }

        elapsed_ms = (asyncio.get_event_loop().time() - t0) * 1000.0
        self._snapshot = PlannerSnapshot(
            timestamp=datetime.now(),
            has_plan=True,
            decision=plan.decision,
            plan=plan.to_dict(),
            trajectory_latlon=traj_latlon,
            obstacles_latlon=obs_latlon,
            goal_latlon=goal_latlon,
            last_error=None,
            tick_count=self._tick_count,
            last_tick_ms=elapsed_ms,
        )

    # ── helpers ─────────────────────────────────────────────────────────

    @staticmethod
    def _goal_in_vessel_frame(
        lat: float,
        lon: float,
        heading_deg: float,
        next_wp: dict,
    ) -> GoalVesselFrame:
        wp_lat = next_wp["lat"]
        wp_lon = next_wp["lon"]
        # haversine_distance returns km; we want meters.
        range_m = haversine_distance(lat, lon, wp_lat, wp_lon) * 1000.0
        compass_deg = calculate_bearing(lat, lon, wp_lat, wp_lon)
        # Bearing relative to vessel heading. + = starboard.
        rel_deg = ((compass_deg - heading_deg) + 540.0) % 360.0 - 180.0
        rel_rad = math.radians(rel_deg)
        x_forward = range_m * math.cos(rel_rad)
        y_lateral = range_m * math.sin(rel_rad)
        return GoalVesselFrame(x_forward_m=x_forward, y_lateral_m=y_lateral)

    def _obstacles_from_batch(
        self,
        cv_batch: Optional[dict],
        corridor_params: CorridorParams,
    ) -> list[ObstaclePoint]:
        if not cv_batch:
            return []
        frames = cv_batch.get("frames") or []
        if not frames:
            return []

        # Use the most recent in-batch frame (last). Each frame's detections
        # share the corridor for that batch, so range estimates are consistent.
        frame = frames[-1]
        image_w = int(frame.get("image_w") or 0)
        image_h = int(frame.get("image_h") or 0)
        detections = frame.get("detections") or []
        if image_w == 0 or image_h == 0 or not detections:
            return []

        # Filter by confidence + in-path flag (only obstacles in the path
        # actually matter to the local planner; out-of-corridor detections
        # are surfaced separately by ObstacleMonitor for situational
        # awareness only).
        kept = [
            d for d in detections
            if float(d.get("confidence", 0.0)) >= self._min_conf
        ]

        poses = estimate_poses_from_detections(
            kept, image_w, image_h, corridor_params,
            max_range_m=self._max_range_m,
        )
        return [
            ObstaclePoint(
                x_forward_m=p.x_forward_m,
                y_lateral_m=p.y_lateral_m,
                radius_m=0.0,  # safety_radius already inflates in the planner
            )
            for p in poses
        ]


# ─── Visualization helpers ──────────────────────────────────────────────────


def _viz_rollout(
    chosen_v: float,
    chosen_omega: float,
    min_speed: float,
    distance_m: float,
    dt_s: float,
    turn_horizon_s: float,
) -> list[tuple[float, float]]:
    """Build a vessel-frame polyline ~distance_m long that reflects the
    DWA decision.

    The DWA's honest rollout uses chosen_v which may be ≤1 m/s when
    avoiding — fine for the radar but invisible on a marine-map zoom.
    Here we use a viz speed floor (`min_speed`) so the resulting line
    always covers ~distance_m of forward travel.

    The chosen omega is applied for `turn_horizon_s` seconds only (= the
    planner's actual rollout horizon). After that the heading is held
    constant and the rest of the line continues straight. Otherwise a
    small omega applied over a 60 s viz horizon would curl into a
    half-circle, completely misrepresenting the DWA decision.
    """
    v = max(chosen_v, min_speed)
    if v <= 1e-3 or distance_m <= 0.0:
        return [(0.0, 0.0)]

    total_time = distance_m / v
    steps = max(8, int(round(total_time / max(dt_s, 0.05))))
    step_dt = total_time / steps

    out: list[tuple[float, float]] = [(0.0, 0.0)]
    x = y = 0.0
    th = 0.0
    t = 0.0
    for _ in range(steps):
        # Apply turn rate only while within the DWA planning horizon.
        omega = chosen_omega if t < turn_horizon_s else 0.0
        x += v * math.cos(th) * step_dt
        y += v * math.sin(th) * step_dt
        th += omega * step_dt
        t += step_dt
        out.append((x, y))
    return out

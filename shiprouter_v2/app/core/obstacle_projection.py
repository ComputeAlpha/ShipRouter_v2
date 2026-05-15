"""
Obstacle Projection
Invert the corridor pinhole+horizon model to lift a 2D image-space bbox
foot point (x, y) into a vessel-relative metric position (range, bearing).

Forward model (already used by obstacle_detector.build_corridor()):
    f_x = (W / 2) / tan(FOV / 2)
    y(d) = y_h + (H - y_h) * (d_near / d)
    u(X, d) = W/2 + f_x * X / d

Inverse (used here):
    d   = d_near * (H - y_h) / (y - y_h)             # range along heading (m)
    X   = (u - W/2) * d / f_x                        # lateral offset (m, +right)
    rng = sqrt(X^2 + d^2)                            # straight-line distance
    bearing_rad = atan2(X, d)                        # 0 = straight ahead

Convention:
    Vessel frame: +x_forward (along heading), +y_lateral (to starboard / right).
    bearing is positive clockwise from straight-ahead.

Limitations to be aware of:
    - Assumes flat sea + camera roll/pitch close to zero.
    - Diverges as y approaches y_h (objects on the horizon read as infinite
      range). We clamp range to OBSTACLE_GATE_RANGE_M in the planner config.
    - No size prior — a single point is returned per detection; safety is
      handled by VESSEL_SAFETY_RADIUS_M.
"""

from __future__ import annotations

import math
from dataclasses import dataclass

from .obstacle_detector import CorridorParams


@dataclass(frozen=True)
class ObstaclePose:
    """Vessel-relative position of a single detected obstacle."""
    # Image-space provenance (so the UI can correlate)
    detection_index: int
    class_name: str
    confidence: float
    foot_x: float
    foot_y: float
    # Metric estimates
    range_m: float            # straight-line distance from vessel
    bearing_deg: float        # 0 = ahead, +ve = starboard (right)
    x_forward_m: float        # forward axis distance (along heading)
    y_lateral_m: float        # lateral offset (+right)
    # Earth-frame projection (filled in by project_to_earth if heading known)
    lat: float | None = None
    lon: float | None = None

    def to_dict(self) -> dict:
        return {
            "detection_index": self.detection_index,
            "class_name": self.class_name,
            "confidence": round(self.confidence, 4),
            "foot": [round(self.foot_x, 1), round(self.foot_y, 1)],
            "range_m": round(self.range_m, 2),
            "bearing_deg": round(self.bearing_deg, 2),
            "x_forward_m": round(self.x_forward_m, 2),
            "y_lateral_m": round(self.y_lateral_m, 2),
            "lat": self.lat,
            "lon": self.lon,
        }


def estimate_pose(
    foot_x: float,
    foot_y: float,
    image_w: int,
    image_h: int,
    params: CorridorParams,
    detection_index: int = 0,
    class_name: str = "",
    confidence: float = 0.0,
    max_range_m: float = 500.0,
) -> ObstaclePose | None:
    """
    Lift a single (foot_x, foot_y) image point into vessel-relative metric
    coords. Returns None if the foot is above the horizon (range undefined)
    or the implied range exceeds max_range_m (likely a far / spurious hit).
    """
    fov_rad = math.radians(params.camera_fov_deg)
    f_x = (image_w / 2.0) / math.tan(fov_rad / 2.0)
    y_h = params.horizon_y_frac * image_h

    if foot_y <= y_h + 1e-6:
        # On or above the horizon — depth ill-defined.
        return None

    d = params.near_distance_m * (image_h - y_h) / (foot_y - y_h)
    if d <= 0 or d > max_range_m:
        return None

    x_lat = (foot_x - image_w / 2.0) * d / f_x
    rng = math.hypot(x_lat, d)
    bearing = math.degrees(math.atan2(x_lat, d))  # +ve = starboard

    return ObstaclePose(
        detection_index=detection_index,
        class_name=class_name,
        confidence=confidence,
        foot_x=foot_x,
        foot_y=foot_y,
        range_m=rng,
        bearing_deg=bearing,
        x_forward_m=d,
        y_lateral_m=x_lat,
    )


def estimate_poses_from_detections(
    detections: list[dict],
    image_w: int,
    image_h: int,
    params: CorridorParams,
    max_range_m: float = 500.0,
) -> list[ObstaclePose]:
    """Project every detection's foot point. Skip any beyond max_range_m
    or above the horizon."""
    poses: list[ObstaclePose] = []
    for i, det in enumerate(detections):
        foot = det.get("foot")
        if not foot:
            continue
        pose = estimate_pose(
            foot_x=float(foot[0]),
            foot_y=float(foot[1]),
            image_w=image_w,
            image_h=image_h,
            params=params,
            detection_index=i,
            class_name=det.get("class_name", ""),
            confidence=float(det.get("confidence", 0.0)),
            max_range_m=max_range_m,
        )
        if pose is not None:
            poses.append(pose)
    return poses


# ─── Vessel-frame → earth-frame ──────────────────────────────────────────────


_EARTH_RADIUS_M = 6_371_000.0


def project_to_earth(
    pose: ObstaclePose,
    vessel_lat: float,
    vessel_lon: float,
    vessel_heading_deg: float,
) -> ObstaclePose:
    """
    Translate a vessel-relative pose to (lat, lon) using vessel heading.

    Returns a new ObstaclePose with lat/lon set. The vessel heading is in
    degrees clockwise from True North (standard nautical convention).
    """
    # Bearing in vessel frame (+ve = starboard) + vessel heading = compass.
    compass = (vessel_heading_deg + pose.bearing_deg) % 360.0
    return _offset_latlon(pose, vessel_lat, vessel_lon, compass)


def _offset_latlon(
    pose: ObstaclePose,
    lat0: float,
    lon0: float,
    compass_deg: float,
) -> ObstaclePose:
    """Walk `pose.range_m` from (lat0, lon0) along `compass_deg` (great-circle)."""
    brg = math.radians(compass_deg)
    ang = pose.range_m / _EARTH_RADIUS_M
    phi1 = math.radians(lat0)
    lam1 = math.radians(lon0)

    phi2 = math.asin(
        math.sin(phi1) * math.cos(ang)
        + math.cos(phi1) * math.sin(ang) * math.cos(brg)
    )
    lam2 = lam1 + math.atan2(
        math.sin(brg) * math.sin(ang) * math.cos(phi1),
        math.cos(ang) - math.sin(phi1) * math.sin(phi2),
    )

    return ObstaclePose(
        detection_index=pose.detection_index,
        class_name=pose.class_name,
        confidence=pose.confidence,
        foot_x=pose.foot_x,
        foot_y=pose.foot_y,
        range_m=pose.range_m,
        bearing_deg=pose.bearing_deg,
        x_forward_m=pose.x_forward_m,
        y_lateral_m=pose.y_lateral_m,
        lat=math.degrees(phi2),
        lon=math.degrees(lam2),
    )


def vessel_xy_to_latlon(
    x_forward_m: float,
    y_lateral_m: float,
    vessel_lat: float,
    vessel_lon: float,
    vessel_heading_deg: float,
) -> tuple[float, float]:
    """Convert a vessel-frame point (forward, lateral) to (lat, lon).

    Used by the planner to surface its rolled-out trajectory in earth
    frame for the map overlay.
    """
    rng = math.hypot(x_forward_m, y_lateral_m)
    if rng < 1e-6:
        return vessel_lat, vessel_lon
    bearing = math.degrees(math.atan2(y_lateral_m, x_forward_m))
    compass = math.radians((vessel_heading_deg + bearing) % 360.0)
    ang = rng / _EARTH_RADIUS_M
    phi1 = math.radians(vessel_lat)
    lam1 = math.radians(vessel_lon)
    phi2 = math.asin(
        math.sin(phi1) * math.cos(ang)
        + math.cos(phi1) * math.sin(ang) * math.cos(compass)
    )
    lam2 = lam1 + math.atan2(
        math.sin(compass) * math.sin(ang) * math.cos(phi1),
        math.cos(ang) - math.sin(phi1) * math.sin(phi2),
    )
    return math.degrees(phi2), math.degrees(lam2)

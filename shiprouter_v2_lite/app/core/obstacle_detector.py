"""
Obstacle Detector
Projects the vessel's safe corridor onto the image plane using a simple
pinhole-plus-horizon model, then flags each detection as in-path or clear.

Geometry (pinhole, camera aligned with vessel heading):
  f_x        = (W/2) / tan(FOV/2)            focal length in pixels
  u(X, d)    = W/2 + f_x * X / d             horizontal projection
  y(d)       = y_h + (H - y_h) * (d_near/d)  vertical projection (1/d mapping)

The corridor has lateral edges at X = ±vessel_width/2 along heading.  In
the image this yields a triangle with base at the bottom of the frame and
apex at the vanishing point (image_w/2, y_h).

Client draws the triangle on a canvas overlay.  We only compute geometry +
in-path flag here; no pixel drawing on the Pi.
"""

import math
from dataclasses import dataclass, field

from ..config import (
    CORRIDOR_VESSEL_WIDTH_M,
    CORRIDOR_CAMERA_FOV_DEG,
    CORRIDOR_HORIZON_Y_FRAC,
    CORRIDOR_NEAR_DISTANCE_M,
)


@dataclass
class CorridorParams:
    vessel_width_m: float = CORRIDOR_VESSEL_WIDTH_M
    camera_fov_deg: float = CORRIDOR_CAMERA_FOV_DEG
    horizon_y_frac: float = CORRIDOR_HORIZON_Y_FRAC
    near_distance_m: float = CORRIDOR_NEAR_DISTANCE_M

    def to_dict(self) -> dict:
        return {
            "vessel_width_m": self.vessel_width_m,
            "camera_fov_deg": self.camera_fov_deg,
            "horizon_y_frac": self.horizon_y_frac,
            "near_distance_m": self.near_distance_m,
        }

    def updated(self, patch: dict) -> "CorridorParams":
        return CorridorParams(
            vessel_width_m=float(patch.get("vessel_width_m", self.vessel_width_m)),
            camera_fov_deg=float(patch.get("camera_fov_deg", self.camera_fov_deg)),
            horizon_y_frac=float(patch.get("horizon_y_frac", self.horizon_y_frac)),
            near_distance_m=float(patch.get("near_distance_m", self.near_distance_m)),
        )


@dataclass
class CorridorPolygon:
    """Triangle (bottom-left, bottom-right, apex) in image pixel coords."""
    image_w: int
    image_h: int
    bottom_left: tuple[float, float]
    bottom_right: tuple[float, float]
    apex: tuple[float, float]

    def to_dict(self) -> dict:
        return {
            "image_w": self.image_w,
            "image_h": self.image_h,
            "bottom_left": list(self.bottom_left),
            "bottom_right": list(self.bottom_right),
            "apex": list(self.apex),
        }


def build_corridor(params: CorridorParams, image_w: int, image_h: int) -> CorridorPolygon:
    """Compute the corridor triangle for the given image dimensions."""
    fov_rad = math.radians(params.camera_fov_deg)
    f_x = (image_w / 2.0) / math.tan(fov_rad / 2.0)

    half_w_px = f_x * (params.vessel_width_m / 2.0) / params.near_distance_m
    cx = image_w / 2.0
    y_h = params.horizon_y_frac * image_h

    bl = (cx - half_w_px, float(image_h))
    br = (cx + half_w_px, float(image_h))
    apex = (cx, y_h)
    return CorridorPolygon(image_w, image_h, bl, br, apex)


def _point_in_triangle(
    p: tuple[float, float],
    a: tuple[float, float],
    b: tuple[float, float],
    c: tuple[float, float],
) -> bool:
    """Sign-of-cross-product test for point-in-triangle."""
    def sign(p1, p2, p3):
        return (p1[0] - p3[0]) * (p2[1] - p3[1]) - (p2[0] - p3[0]) * (p1[1] - p3[1])

    d1 = sign(p, a, b)
    d2 = sign(p, b, c)
    d3 = sign(p, c, a)
    has_neg = (d1 < 0) or (d2 < 0) or (d3 < 0)
    has_pos = (d1 > 0) or (d2 > 0) or (d3 > 0)
    return not (has_neg and has_pos)


def flag_detections(
    detections: list[dict],
    corridor: CorridorPolygon,
    min_confidence: float = 0.0,
) -> list[dict]:
    """
    Annotate each detection dict with `in_path: bool` and `foot: [x, y]`.
    `foot` is the bottom-center of the bbox — the point that best represents
    where the object meets the water surface.
    Returns a new list; does not mutate the input.
    """
    flagged = []
    for det in detections:
        x1, y1, x2, y2 = det["bbox_xyxy"]
        foot = ((x1 + x2) / 2.0, y2)
        in_path = (
            det.get("confidence", 0.0) >= min_confidence
            and _point_in_triangle(foot, corridor.bottom_left, corridor.bottom_right, corridor.apex)
        )
        flagged.append({**det, "in_path": in_path, "foot": [foot[0], foot[1]]})
    return flagged


def any_in_path(detections: list[dict]) -> bool:
    """True if any detection is flagged in_path."""
    return any(d.get("in_path") for d in detections)

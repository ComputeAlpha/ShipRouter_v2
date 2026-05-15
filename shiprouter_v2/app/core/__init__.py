"""
Core Algorithms Package
Pure computational logic without hardware dependencies
"""

from .navigation import (
    NavigationResult,
    haversine_distance,
    calculate_bearing,
    bearing_to_cardinal,
    calculate_navigation,
    calculate_eta_hours,
    format_eta,
    km_to_nautical_miles,
    nautical_miles_to_km
)
from .harbor_manager import (
    Harbor,
    HarborWithDistance,
    HarborManager
)
from .fuel_monitor import (
    EmergencyState,
    FuelMonitorState,
    FuelMonitor
)
from .obstacle_detector import (
    CorridorParams,
    CorridorPolygon,
    build_corridor,
    flag_detections,
    any_in_path,
)
from .obstacle_monitor import (
    ObstacleMonitor,
    ObstacleMonitorState,
)
from .obstacle_projection import (
    ObstaclePose,
    estimate_pose,
    estimate_poses_from_detections,
    project_to_earth,
    vessel_xy_to_latlon,
)
from .vessel_model import (
    VesselLimits,
    VesselState,
    rollout,
)
from .local_planner import (
    DWAConfig,
    DWAWeights,
    GoalVesselFrame,
    LocalPlan,
    LocalPlanner,
    ObstaclePoint,
    TrajectoryCandidate,
)

# Sea routing (may not be available if geodata not installed)
try:
    from .geo_classifier import GeoClassifier, ClassificationResult
    from .navigation_grid import NavigationGrid, GridNode, GridGenerator
    from .route_engine import RouteEngine, SeaRoute, RouteWaypoint
    from .sea_router import SeaRouter, NavigationGuidance, get_sea_router
    HAS_SEA_ROUTING = True
except ImportError:
    HAS_SEA_ROUTING = False

__all__ = [
    # Navigation
    'NavigationResult',
    'haversine_distance',
    'calculate_bearing',
    'bearing_to_cardinal',
    'calculate_navigation',
    'calculate_eta_hours',
    'format_eta',
    'km_to_nautical_miles',
    'nautical_miles_to_km',
    # Harbor
    'Harbor',
    'HarborWithDistance',
    'HarborManager',
    # Fuel
    'EmergencyState',
    'FuelMonitorState',
    'FuelMonitor',
    # Obstacle / CV corridor
    'CorridorParams',
    'CorridorPolygon',
    'build_corridor',
    'flag_detections',
    'any_in_path',
    'ObstacleMonitor',
    'ObstacleMonitorState',
    # Obstacle world projection
    'ObstaclePose',
    'estimate_pose',
    'estimate_poses_from_detections',
    'project_to_earth',
    'vessel_xy_to_latlon',
    # Vessel kinematics
    'VesselLimits',
    'VesselState',
    'rollout',
    # Local planner (DWA)
    'DWAConfig',
    'DWAWeights',
    'GoalVesselFrame',
    'LocalPlan',
    'LocalPlanner',
    'ObstaclePoint',
    'TrajectoryCandidate',
    # Sea routing flag
    'HAS_SEA_ROUTING',
]

# Add sea routing exports if available
if HAS_SEA_ROUTING:
    __all__.extend([
        'GeoClassifier',
        'ClassificationResult',
        'NavigationGrid',
        'GridNode',
        'GridGenerator',
        'RouteEngine',
        'SeaRoute',
        'RouteWaypoint',
        'SeaRouter',
        'NavigationGuidance',
        'get_sea_router',
    ])
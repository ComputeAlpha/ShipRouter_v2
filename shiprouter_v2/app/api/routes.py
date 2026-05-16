"""
API Routes
FastAPI REST and WebSocket endpoints
"""

import asyncio
import logging
from typing import List

from fastapi import APIRouter, WebSocket, WebSocketDisconnect, HTTPException
from fastapi.responses import JSONResponse
from pydantic import BaseModel

from ..services import get_router_service, SystemState

logger = logging.getLogger(__name__)

router = APIRouter()


# =============================================================================
# Pydantic Models for Request/Response
# =============================================================================

class HarborSelectRequest(BaseModel):
    harbor_name: str


class AcknowledgeResponse(BaseModel):
    success: bool
    message: str


class CorridorParamsRequest(BaseModel):
    vessel_width_m: float | None = None
    camera_fov_deg: float | None = None
    horizon_y_frac: float | None = None
    near_distance_m: float | None = None


class HarborResponse(BaseModel):
    name: str
    latitude: float
    longitude: float
    description: str = ""


class StatusResponse(BaseModel):
    status: str
    message: str


# =============================================================================
# WebSocket Connection Manager
# =============================================================================

class ConnectionManager:
    """Manages WebSocket connections for real-time updates"""
    
    def __init__(self):
        self.active_connections: List[WebSocket] = []
    
    async def connect(self, websocket: WebSocket):
        await websocket.accept()
        self.active_connections.append(websocket)
        logger.info(f"WebSocket connected. Total: {len(self.active_connections)}")
    
    def disconnect(self, websocket: WebSocket):
        if websocket in self.active_connections:
            self.active_connections.remove(websocket)
        logger.info(f"WebSocket disconnected. Total: {len(self.active_connections)}")
    
    async def broadcast(self, data: dict):
        """Send data to all connected clients"""
        disconnected = []
        for connection in self.active_connections:
            try:
                await connection.send_json(data)
            except Exception as e:
                logger.warning(f"Failed to send to WebSocket: {e}")
                disconnected.append(connection)
        
        # Clean up disconnected clients
        for conn in disconnected:
            self.disconnect(conn)


manager = ConnectionManager()


# =============================================================================
# REST Endpoints
# =============================================================================

@router.get("/status")
async def get_status():
    """Get current system status"""
    service = get_router_service()
    state = service.get_state()
    return state.to_dict()


@router.get("/harbors")
async def get_harbors():
    """Get all available harbors"""
    service = get_router_service()
    harbors = service.get_all_harbors()
    return [h.to_dict() for h in harbors]


@router.get("/harbors/distances")
async def get_harbors_with_distances():
    """Get all harbors with distances from current position"""
    service = get_router_service()
    state = service.get_state()
    
    if not state.gps_valid:
        return JSONResponse(
            status_code=400,
            content={"error": "GPS position not available"}
        )
    
    harbors = service.get_harbors_with_distances()
    return [h.to_dict() for h in harbors]


@router.get("/harbors/nearest")
async def get_nearest_harbors():
    """Get nearest harbors from current position"""
    service = get_router_service()
    state = service.get_state()
    return [h.to_dict() for h in state.nearest_harbors]


@router.post("/harbor/select")
async def select_harbor(request: HarborSelectRequest):
    """Select a harbor as navigation destination"""
    service = get_router_service()
    
    success = service.select_harbor(request.harbor_name)
    
    if not success:
        state = service.get_state()
        if state.system_mode == "emergency":
            raise HTTPException(
                status_code=400,
                detail="Cannot select harbor in emergency mode"
            )
        raise HTTPException(
            status_code=404,
            detail=f"Harbor not found: {request.harbor_name}"
        )
    
    return {"success": True, "selected": request.harbor_name}


@router.post("/harbor/clear")
async def clear_harbor_selection():
    """Clear current harbor selection"""
    service = get_router_service()
    service.clear_selection()
    return {"success": True}


@router.post("/emergency/acknowledge")
async def acknowledge_emergency():
    """Acknowledge and exit emergency mode"""
    service = get_router_service()
    
    success = service.acknowledge_emergency()
    
    if not success:
        raise HTTPException(
            status_code=400,
            detail="Not in a state that can be acknowledged"
        )
    
    return AcknowledgeResponse(
        success=True,
        message="Emergency mode cleared"
    )


@router.get("/navigation")
async def get_navigation():
    """Get current navigation data"""
    service = get_router_service()
    state = service.get_state()
    
    return {
        "system_mode": state.system_mode,
        "gps_valid": state.gps_valid,
        "position": {
            "latitude": state.latitude,
            "longitude": state.longitude,
            "heading": state.heading,
            "speed_knots": state.speed_knots
        },
        "destination": state.destination.to_dict() if state.destination else None,
        "nearest_harbors": [h.to_dict() for h in state.nearest_harbors]
    }


@router.get("/fuel")
async def get_fuel_status():
    """Get current fuel status"""
    service = get_router_service()
    state = service.get_state()
    
    return {
        "status": state.fuel_status,
        "is_low": state.fuel_status == 0,
        "state": state.fuel_state.to_dict() if state.fuel_state else None
    }


@router.get("/connection")
async def get_connection_status():
    """Get serial connection status"""
    service = get_router_service()
    state = service.get_state()
    
    return {
        "connected": state.serial_connected,
        "status": state.connection_status
    }


@router.get("/sea-routing/status")
async def get_sea_routing_status():
    """Get sea routing availability and status"""
    service = get_router_service()
    state = service.get_state()
    
    return {
        "available": state.sea_routing_available,
        "is_on_sea": state.is_on_sea,
        "terrain_type": state.terrain_type,
        "grid_nodes": service.sea_router.grid_node_count if service.sea_router else 0
    }


@router.get("/sea-routing/route")
async def get_current_sea_route():
    """Get current sea route with waypoints"""
    service = get_router_service()
    state = service.get_state()
    
    if not state.sea_routing_available:
        return JSONResponse(
            status_code=503,
            content={"error": "Sea routing not available - geodata not installed"}
        )
    
    return {
        "route": state.sea_route,
        "waypoints": state.route_waypoints,
        "guidance": state.navigation_guidance
    }


@router.get("/sea-routing/terrain")
async def check_terrain():
    """Check if current position is on land or sea"""
    service = get_router_service()
    state = service.get_state()
    
    if not state.gps_valid:
        return JSONResponse(
            status_code=400,
            content={"error": "GPS position not available"}
        )
    
    return {
        "latitude": state.latitude,
        "longitude": state.longitude,
        "is_on_sea": state.is_on_sea,
        "terrain_type": state.terrain_type
    }


# =============================================================================
# Computer Vision / Obstacle routes
# =============================================================================

@router.get("/cv/status")
async def get_cv_status():
    """Lightweight CV service status (no frames)."""
    service = get_router_service()
    return service.cv_service.status()


@router.get("/cv/latest")
async def get_cv_latest():
    """Latest batch including annotated frames (base64 JPEGs)."""
    service = get_router_service()
    batch = service.cv_service.get_latest()
    if batch is None:
        return JSONResponse(status_code=204, content=None)
    return batch.to_dict()


@router.get("/cv/params")
async def get_cv_params():
    """Current corridor parameters."""
    service = get_router_service()
    return service.cv_service.get_params().to_dict()


@router.post("/cv/params")
async def set_cv_params(req: CorridorParamsRequest):
    """Patch corridor parameters (any subset)."""
    service = get_router_service()
    patch = {k: v for k, v in req.dict().items() if v is not None}
    updated = service.cv_service.set_params(patch)
    return updated.to_dict()


@router.post("/obstacle/acknowledge")
async def acknowledge_obstacle():
    """Acknowledge + clear the obstacle alarm (only works in AWAITING_ACK)."""
    service = get_router_service()
    ok = service.cv_service.acknowledge_obstacle()
    if not ok:
        raise HTTPException(
            status_code=400,
            detail="Obstacle alarm not in awaiting-acknowledgment state",
        )
    return AcknowledgeResponse(success=True, message="Obstacle alarm cleared")


@router.get("/lora/status")
async def get_lora_status():
    """LoRa telemetry counters + last TX result."""
    service = get_router_service()
    return service.lora_service.status()


# =============================================================================
# Local Planner (DWA) routes
# =============================================================================

@router.get("/planner/status")
async def get_planner_status():
    """Static planner config + tick counters."""
    service = get_router_service()
    return service.local_planner_service.status()


@router.get("/planner/latest")
async def get_planner_latest():
    """Latest LocalPlanSnapshot. Includes trajectory in vessel + earth
    frames, obstacles in earth frame for the map, and a decimated DWA
    candidates summary for the mini-radar."""
    service = get_router_service()
    return service.local_planner_service.get_snapshot().to_dict()


@router.get("/emulation/feedback")
async def get_emulation_feedback():
    """Emulation feedback status — the integrated course/speed last pushed
    to the GPS-emulated firmware. {"enabled": false} on a real-GPS build."""
    service = get_router_service()
    svc = service.emulation_feedback_service
    if svc is None:
        return {"enabled": False}
    return {"enabled": True, **svc.status()}


# =============================================================================
# WebSocket Endpoint
# =============================================================================

@router.websocket("/ws")
async def websocket_endpoint(websocket: WebSocket):
    """
    WebSocket endpoint for real-time updates.
    
    Sends system state updates at configured interval.
    """
    await manager.connect(websocket)
    service = get_router_service()
    
    try:
        while True:
            # Send current state
            state = service.get_state()
            await websocket.send_json({
                "type": "state_update",
                "data": state.to_dict()
            })
            
            # Wait for next update interval (0.5s as per requirement)
            await asyncio.sleep(0.5)
            
    except WebSocketDisconnect:
        manager.disconnect(websocket)
    except Exception as e:
        logger.error(f"WebSocket error: {e}")
        manager.disconnect(websocket)


# =============================================================================
# Utility function for broadcasting from service
# =============================================================================

async def broadcast_state_update(state: SystemState):
    """Broadcast state update to all WebSocket clients"""
    await manager.broadcast({
        "type": "state_update",
        "data": state.to_dict()
    })
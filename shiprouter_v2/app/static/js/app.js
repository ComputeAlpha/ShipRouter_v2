/**
 * ShipRouter - Frontend Application
 * Handles WebSocket connection, Leaflet map, and UI updates
 */

// =============================================================================
// Configuration
// =============================================================================

const CONFIG = {
    WS_RECONNECT_INTERVAL: 3000,
    TOAST_DURATION: 5000,
    MAP_DEFAULT_CENTER: [12.5, 80.0],  // Tamil Nadu coast
    MAP_DEFAULT_ZOOM: 8,
    MAP_TILE_URL: 'https://{s}.basemaps.cartocdn.com/dark_all/{z}/{x}/{y}{r}.png',
    MAP_ATTRIBUTION: '&copy; <a href="https://www.openstreetmap.org/copyright">OpenStreetMap</a> &copy; <a href="https://carto.com/">CARTO</a>'
};

// =============================================================================
// State
// =============================================================================

const state = {
    connected: false,
    systemMode: 'normal',
    fuelLow: false,
    gpsValid: false,
    currentPosition: null,
    selectedHarbor: null,
    destination: null,
    nearestHarbors: [],
    harbors: [],
    // Sea routing
    seaRoutingAvailable: false,
    isOnSea: true,
    terrainType: 'unknown',
    seaRoute: null,
    routeWaypoints: [],
    navigationGuidance: null,
    // Embarkation
    embarkation: null
};

// =============================================================================
// DOM Elements
// =============================================================================

const elements = {
    // Connection
    connectionBadge: document.getElementById('connectionBadge'),
    
    // Mode
    modeCard: document.getElementById('modeCard'),
    systemMode: document.getElementById('systemMode'),
    
    // Fuel
    fuelCard: document.getElementById('fuelCard'),
    fuelIndicator: document.getElementById('fuelIndicator'),
    fuelLevel: document.getElementById('fuelLevel'),
    fuelText: document.getElementById('fuelText'),
    
    // GPS
    gpsStatus: document.getElementById('gpsStatus'),
    gpsPosition: document.getElementById('gpsPosition'),
    gpsSpeed: document.getElementById('gpsSpeed'),
    gpsHeading: document.getElementById('gpsHeading'),
    gpsSatellites: document.getElementById('gpsSatellites'),
    
    // Harbor
    harborSelect: document.getElementById('harborSelect'),
    clearHarborBtn: document.getElementById('clearHarborBtn'),
    
    // Navigation
    navCard: document.getElementById('navCard'),
    navDisplay: document.getElementById('navDisplay'),
    navDestination: document.getElementById('navDestination'),
    navMetrics: document.getElementById('navMetrics'),
    navDistance: document.getElementById('navDistance'),
    navBearing: document.getElementById('navBearing'),
    navCardinal: document.getElementById('navCardinal'),
    
    // Nearest
    nearestCard: document.getElementById('nearestCard'),
    nearestList: document.getElementById('nearestList'),
    
    // Emergency
    emergencyActions: document.getElementById('emergencyActions'),
    acknowledgeBtn: document.getElementById('acknowledgeBtn'),

    // Toast
    toastContainer: document.getElementById('toastContainer'),

    // CV panel
    cvBatchId: document.getElementById('cvBatchId'),
    cvImage: document.getElementById('cvImage'),
    cvOverlay: document.getElementById('cvOverlay'),
    cvEmpty: document.getElementById('cvEmpty'),
    cvDetList: document.getElementById('cvDetList'),
    cvLora: document.getElementById('cvLora'),
    cvAckBtn: document.getElementById('cvAckBtn'),
    obstacleBadge: document.getElementById('obstacleBadge'),
    cpWidth: document.getElementById('cpWidth'),
    cpFov: document.getElementById('cpFov'),
    cpHorizon: document.getElementById('cpHorizon'),
    cpWidthVal: document.getElementById('cpWidthVal'),
    cpFovVal: document.getElementById('cpFovVal'),
    cpHorizonVal: document.getElementById('cpHorizonVal'),

    // Local planner (DWA)
    plannerBadge: document.getElementById('plannerBadge'),
    plannerVel: document.getElementById('plannerVel'),
    plannerOmega: document.getElementById('plannerOmega'),
    plannerClearance: document.getElementById('plannerClearance'),
    plannerReason: document.getElementById('plannerReason'),
    plannerRadar: document.getElementById('plannerRadar'),
};

// CV panel local state
const cv = {
    currentBatchId: null,
    currentBatch: null,
    frameIndex: 0,
    rotateTimer: null,
    previewFps: 5.0,  // annotated-frame playback rate; synced from server config
    params: { vessel_width_m: 5.0, camera_fov_deg: 60.0, horizon_y_frac: 0.55, near_distance_m: 3.0 },
};

// =============================================================================
// Map Setup
// =============================================================================

let map;
let vesselMarker;
let harborMarkers = {};
let destinationLine;
let seaRouteLine;
let waypointMarkers = [];
let embarkationVisible = false;  // Track embarkation section visibility

// Local planner map layers (DWA).
// We no longer draw a free-floating overlay polyline for the chosen
// trajectory. Instead, the global sea route's local section is spliced
// with the DWA trajectory, so the route line itself bends around
// obstacles. `localOverlayLine` is a thin dashed overlay on just the
// local section, colored by decision (follow/avoid/hold).
let localOverlayLine = null;
let plannerObstacleLayer = null;   // L.LayerGroup of detected obstacles
const planner = {
    latest: null,                  // last LocalPlanSnapshot received over WS
};
const LOCAL_SPLICE_DISTANCE_M = 150;  // length along global route to reshape

function initMap() {
    map = L.map('map', {
        center: CONFIG.MAP_DEFAULT_CENTER,
        zoom: CONFIG.MAP_DEFAULT_ZOOM,
        zoomControl: true
    });
    
    L.tileLayer(CONFIG.MAP_TILE_URL, {
        attribution: CONFIG.MAP_ATTRIBUTION,
        maxZoom: 18
    }).addTo(map);
    
    // Create vessel marker (initially hidden)
    const vesselIcon = L.divIcon({
        className: 'vessel-marker',
        iconSize: [20, 20],
        iconAnchor: [10, 10]
    });
    
    vesselMarker = L.marker([0, 0], { 
        icon: vesselIcon,
        zIndexOffset: 1000
    });
}

function updateVesselPosition(lat, lon) {
    if (!map) return;
    
    if (lat && lon) {
        vesselMarker.setLatLng([lat, lon]);
        if (!map.hasLayer(vesselMarker)) {
            vesselMarker.addTo(map);
        }
    }
}

function loadHarborMarkers(harbors) {
    // Clear existing markers
    Object.values(harborMarkers).forEach(marker => map.removeLayer(marker));
    harborMarkers = {};
    
    harbors.forEach(harbor => {
        const icon = L.divIcon({
            className: 'harbor-marker',
            iconSize: [14, 14],
            iconAnchor: [7, 7]
        });
        
        const marker = L.marker([harbor.latitude, harbor.longitude], { icon })
            .bindPopup(`
                <div class="popup-title">${harbor.name}</div>
                <div class="popup-info">${harbor.description || 'Harbor'}</div>
            `);
        
        marker.addTo(map);
        harborMarkers[harbor.name] = marker;
    });
}

function updateDestinationMarker(harborName, isEmergency = false) {
    // Reset all harbor markers
    Object.entries(harborMarkers).forEach(([name, marker]) => {
        const icon = L.divIcon({
            className: 'harbor-marker',
            iconSize: [14, 14],
            iconAnchor: [7, 7]
        });
        marker.setIcon(icon);
    });
    
    // Highlight destination
    if (harborName && harborMarkers[harborName]) {
        const className = isEmergency ? 'harbor-marker emergency' : 'harbor-marker destination';
        const size = isEmergency ? [20, 20] : [18, 18];
        const anchor = isEmergency ? [10, 10] : [9, 9];
        
        const icon = L.divIcon({
            className,
            iconSize: size,
            iconAnchor: anchor
        });
        harborMarkers[harborName].setIcon(icon);
    }
}

function drawDestinationLine(fromLat, fromLon, toLat, toLon, isEmergency = false) {
    // Remove existing line
    if (destinationLine) {
        map.removeLayer(destinationLine);
    }
    
    if (!fromLat || !fromLon || !toLat || !toLon) return;
    
    const color = isEmergency ? '#ff3355' : '#ffaa00';
    
    destinationLine = L.polyline(
        [[fromLat, fromLon], [toLat, toLon]],
        { 
            color, 
            weight: 2, 
            dashArray: '10, 10',
            opacity: 0.8
        }
    ).addTo(map);
}

function drawSeaRoute(waypoints, isEmergency = false, localPlan = null) {
    // Clear existing sea route + local overlay
    if (seaRouteLine) { map.removeLayer(seaRouteLine); seaRouteLine = null; }
    if (localOverlayLine) { map.removeLayer(localOverlayLine); localOverlayLine = null; }
    waypointMarkers.forEach(marker => map.removeLayer(marker));
    waypointMarkers = [];

    if (!waypoints || waypoints.length < 2) return;

    // Decide if we're splicing the local plan into the global route.
    let splice = null;
    if (localPlan && localPlan.has_plan
        && Array.isArray(localPlan.trajectory_latlon)
        && localPlan.trajectory_latlon.length >= 2) {
        splice = spliceRouteForLocalPlan(
            waypoints,
            localPlan.trajectory_latlon,
            LOCAL_SPLICE_DISTANCE_M,
        );
    }

    // Spliced coords if available, else the raw global coords.
    const fullCoords = splice ? splice.fullCoords : waypoints.map(wp => [wp.lat, wp.lon]);

    // Draw main route line (solid).
    const color = isEmergency ? '#ff3355' : '#00ff88';
    seaRouteLine = L.polyline(fullCoords, {
        color,
        weight: 3,
        opacity: 0.9,
    }).addTo(map);

    // Overlay the local section in the DWA decision color (dashed).
    if (splice && splice.localCoords.length >= 2) {
        const decision = (localPlan && localPlan.decision) || 'follow';
        const localColor = decision === 'avoid' ? '#ffaa00'
                         : decision === 'hold'  ? '#ff3355'
                         : '#00aaff';
        localOverlayLine = L.polyline(splice.localCoords, {
            color: localColor,
            weight: 5,
            opacity: 0.95,
            dashArray: '6, 8',
        }).addTo(map);
    }

    // Markers — only for the GLOBAL waypoints (not for the dense DWA
    // trajectory points, which would create dozens of dots).
    waypoints.forEach((wp, index) => {
        if (wp.is_origin || wp.is_destination) return;

        const icon = L.divIcon({
            className: 'waypoint-marker',
            iconSize: [10, 10],
            iconAnchor: [5, 5],
            html: `<div class="waypoint-dot">${index}</div>`,
        });

        const marker = L.marker([wp.lat, wp.lon], { icon })
            .bindPopup(`
                <div class="popup-title">Waypoint ${index}</div>
                <div class="popup-info">
                    ${wp.distance_from_prev_km?.toFixed(1) || '--'} km from prev<br>
                    ${wp.bearing_to_next?.toFixed(0) || '--'}° ${wp.cardinal_to_next || ''}
                </div>
            `);

        marker.addTo(map);
        waypointMarkers.push(marker);
    });
}

function clearSeaRoute() {
    if (seaRouteLine) { map.removeLayer(seaRouteLine); seaRouteLine = null; }
    if (localOverlayLine) { map.removeLayer(localOverlayLine); localOverlayLine = null; }
    waypointMarkers.forEach(marker => map.removeLayer(marker));
    waypointMarkers = [];
}

// ── Splicing the DWA trajectory into the global route ──────────────────────
// The global route is a list of waypoints starting from the vessel's
// current position. The local plan's `trajectory_latlon` is a short
// rollout (~150 m, the DWA viz horizon) also starting at the vessel and
// possibly bending around obstacles.
//
// To produce ONE route line where the local section visibly deflects
// (instead of a floating overlay), we replace the first `spliceDistanceM`
// of the global route with the DWA trajectory and rejoin the global
// route at the interpolated cut-point. Returned:
//   {
//     fullCoords:  [...vessel, ...dwa, exitPt, ...remainingGlobal],
//     localCoords: [...vessel, ...dwa, exitPt],   // subset for the overlay
//   }
function spliceRouteForLocalPlan(globalWaypoints, trajLatLon, spliceDistanceM) {
    if (!globalWaypoints || globalWaypoints.length < 2) return null;
    if (!trajLatLon || trajLatLon.length < 2) return null;

    const globalCoords = globalWaypoints.map(wp => [wp.lat, wp.lon]);

    // Walk the global polyline, accumulate haversine distance, find the
    // segment containing spliceDistanceM.
    let cum = 0;
    let exitIdx = -1;
    let exitLatLon = null;
    for (let i = 1; i < globalCoords.length; i++) {
        const segDist = haversineMeters(globalCoords[i - 1], globalCoords[i]);
        if (cum + segDist >= spliceDistanceM) {
            const t = (spliceDistanceM - cum) / Math.max(segDist, 1e-6);
            exitLatLon = [
                globalCoords[i - 1][0] + t * (globalCoords[i][0] - globalCoords[i - 1][0]),
                globalCoords[i - 1][1] + t * (globalCoords[i][1] - globalCoords[i - 1][1]),
            ];
            exitIdx = i;  // remaining global = globalCoords.slice(exitIdx)
            break;
        }
        cum += segDist;
    }

    // The DWA trajectory already starts at the vessel position.
    const localCoords = trajLatLon.map(p => [p[0], p[1]]);

    if (exitLatLon === null) {
        // Global route is shorter than spliceDistanceM (vessel is near
        // destination) — just use the DWA trajectory; no rejoin needed.
        return { fullCoords: localCoords, localCoords };
    }

    // Local section ends at the rejoin point.
    localCoords.push(exitLatLon);

    // Full spliced route = local section + rest of the global route.
    const fullCoords = localCoords.slice();
    for (let i = exitIdx; i < globalCoords.length; i++) {
        fullCoords.push(globalCoords[i]);
    }
    return { fullCoords, localCoords };
}

function haversineMeters(a, b) {
    const R = 6371000;
    const lat1 = a[0] * Math.PI / 180;
    const lat2 = b[0] * Math.PI / 180;
    const dlat = lat2 - lat1;
    const dlon = (b[1] - a[1]) * Math.PI / 180;
    const x = Math.sin(dlat / 2) ** 2
            + Math.cos(lat1) * Math.cos(lat2) * Math.sin(dlon / 2) ** 2;
    return 2 * R * Math.asin(Math.min(1, Math.sqrt(x)));
}

// =============================================================================
// WebSocket Connection
// =============================================================================

let ws;
let wsReconnectTimeout;

function connectWebSocket() {
    const wsUrl = `ws://${window.location.host}/api/ws`;
    
    ws = new WebSocket(wsUrl);
    
    ws.onopen = () => {
        console.log('WebSocket connected');
        state.connected = true;
        updateConnectionUI(true);
    };
    
    ws.onclose = () => {
        console.log('WebSocket disconnected');
        state.connected = false;
        updateConnectionUI(false);
        
        // Attempt reconnection
        clearTimeout(wsReconnectTimeout);
        wsReconnectTimeout = setTimeout(connectWebSocket, CONFIG.WS_RECONNECT_INTERVAL);
    };
    
    ws.onerror = (error) => {
        console.error('WebSocket error:', error);
    };
    
    ws.onmessage = (event) => {
        try {
            const message = JSON.parse(event.data);
            if (message.type === 'state_update') {
                handleStateUpdate(message.data);
            }
        } catch (e) {
            console.error('Failed to parse WebSocket message:', e);
        }
    };
}

// =============================================================================
// State Update Handler
// =============================================================================

function handleStateUpdate(data) {
    // Capture the local plan EARLY so the navigation block below can splice
    // it into the global sea route polyline in a single drawSeaRoute call.
    planner.latest = data.local_plan || null;

    // Connection
    if (data.connection) {
        updateConnectionUI(data.connection.serial_connected);
    }
    
    // GPS
    if (data.gps) {
        updateGPSUI(data.gps);
        state.gpsValid = data.gps.valid;
        state.currentPosition = data.gps.valid ? 
            { lat: data.gps.latitude, lon: data.gps.longitude } : null;
        
        if (data.gps.valid) {
            updateVesselPosition(data.gps.latitude, data.gps.longitude);
        }
    }
    
    // Fuel
    if (data.fuel) {
        updateFuelUI(data.fuel);
        state.fuelLow = data.fuel.is_low;
    }
    
    // Sea routing - update state first
    if (data.sea_routing) {
        state.seaRoutingAvailable = data.sea_routing.available;
        state.isOnSea = data.sea_routing.is_on_sea;
        state.terrainType = data.sea_routing.terrain_type;
        state.seaRoute = data.sea_routing.route;
        state.routeWaypoints = data.sea_routing.waypoints || [];
        state.navigationGuidance = data.sea_routing.guidance;
        
        updateTerrainUI(data.sea_routing);
    }
    
    // Embarkation - pass current terrain state
    state.embarkation = data.embarkation;
    updateEmbarkationUI(data.embarkation, state.isOnSea);
    
    // Navigation
    if (data.navigation) {
        state.systemMode = data.navigation.system_mode;
        state.destination = data.navigation.destination;
        state.nearestHarbors = data.navigation.nearest_harbors || [];
        state.selectedHarbor = data.navigation.selected_harbor;
        
        updateModeUI(data.navigation.system_mode);
        updateNavigationUI(data.navigation, data.sea_routing);
        updateNearestUI(data.navigation.nearest_harbors);
        
        // Update map
        const isEmergency = data.navigation.system_mode === 'emergency';
        
        if (data.navigation.destination) {
            const dest = data.navigation.destination;
            updateDestinationMarker(dest.name, isEmergency);
            
            // Draw sea route if available, otherwise draw direct line.
            // The local plan (if any) is spliced into the route's first
            // ~150 m so the polyline itself bends around obstacles.
            if (state.routeWaypoints && state.routeWaypoints.length > 0) {
                drawSeaRoute(state.routeWaypoints, isEmergency, planner.latest);
                // Hide direct line when we have sea route
                if (destinationLine) {
                    map.removeLayer(destinationLine);
                    destinationLine = null;
                }
            } else if (state.currentPosition) {
                // Fallback to direct line
                clearSeaRoute();
                drawDestinationLine(
                    state.currentPosition.lat,
                    state.currentPosition.lon,
                    dest.latitude,
                    dest.longitude,
                    isEmergency
                );
            }
            
            // Highlight embarkation harbor if on land
            if (state.embarkation && state.embarkation.required) {
                highlightEmbarkationHarbor(state.embarkation.harbor);
            }
        } else {
            updateDestinationMarker(null);
            clearSeaRoute();
            if (destinationLine) {
                map.removeLayer(destinationLine);
                destinationLine = null;
            }
        }
    }
    
    // Emergency acknowledgment button
    const showAckBtn = data.fuel?.state?.awaiting_acknowledgment || false;
    elements.emergencyActions.style.display = showAckBtn ? 'block' : 'none';

    // CV + obstacle + LoRa
    handleCvUpdate(data.cv);
    handleLoraUpdate(data.lora);

    // Local planner (DWA) — receives the same snapshot the /api/planner/latest
    // endpoint returns, embedded in the periodic state push.
    handleLocalPlanUpdate(data.local_plan);
}

// =============================================================================
// CV Panel
// =============================================================================

function handleCvUpdate(cvData) {
    if (!cvData) return;

    // Preview playback rate is server-driven (config.CV_PREVIEW_FPS).
    if (typeof cvData.preview_fps === 'number' && cvData.preview_fps > 0
            && cvData.preview_fps !== cv.previewFps) {
        cv.previewFps = cvData.preview_fps;
        if (cv.rotateTimer) startFrameRotation();  // re-arm at the new rate
    }

    // Keep sliders in sync with server params (first time only)
    if (cvData.params && !cv._paramsSynced) {
        cv.params = { ...cv.params, ...cvData.params };
        elements.cpWidth.value = cv.params.vessel_width_m;
        elements.cpFov.value = cv.params.camera_fov_deg;
        elements.cpHorizon.value = cv.params.horizon_y_frac;
        elements.cpWidthVal.textContent = cv.params.vessel_width_m.toFixed(1);
        elements.cpFovVal.textContent = Math.round(cv.params.camera_fov_deg);
        elements.cpHorizonVal.textContent = cv.params.horizon_y_frac.toFixed(2);
        cv._paramsSynced = true;
    }

    // Obstacle alarm banner
    const obs = cvData.obstacle;
    const alarming = obs && (obs.is_active || obs.awaiting_acknowledgment);
    elements.obstacleBadge.classList.toggle('alarm', !!alarming);
    const badgeText = elements.obstacleBadge.querySelector('.obstacle-text');
    if (obs) {
        if (obs.is_active) badgeText.textContent = `OBSTACLE (${obs.last_object_count})`;
        else if (obs.awaiting_acknowledgment) badgeText.textContent = 'AWAITING ACK';
        else badgeText.textContent = 'CLEAR';
    } else {
        badgeText.textContent = 'CLEAR';
    }
    elements.cvAckBtn.style.display = obs && obs.awaiting_acknowledgment ? 'inline-block' : 'none';

    // New batch → fetch full payload
    const summary = cvData.batch_summary;
    if (summary && summary.batch_id && summary.batch_id !== cv.currentBatchId) {
        cv.currentBatchId = summary.batch_id;
        elements.cvBatchId.textContent = summary.batch_id;
        fetchLatestBatch();
    }
}

async function fetchLatestBatch() {
    try {
        const r = await fetch('/api/cv/latest');
        if (r.status === 204) return;
        if (!r.ok) return;
        const batch = await r.json();
        cv.currentBatch = batch;
        cv.frameIndex = 0;
        renderCurrentFrame();
        startFrameRotation();
    } catch (e) {
        console.warn('Failed to fetch latest CV batch:', e);
    }
}

function startFrameRotation() {
    if (cv.rotateTimer) clearInterval(cv.rotateTimer);
    const periodMs = Math.max(40, Math.round(1000 / (cv.previewFps || 5.0)));
    cv.rotateTimer = setInterval(() => {
        if (!cv.currentBatch || !cv.currentBatch.frames.length) return;
        cv.frameIndex = (cv.frameIndex + 1) % cv.currentBatch.frames.length;
        renderCurrentFrame();
    }, periodMs);
}

function renderCurrentFrame() {
    if (!cv.currentBatch) return;
    const frame = cv.currentBatch.frames[cv.frameIndex];
    if (!frame) return;

    // Annotated JPEG
    elements.cvImage.onload = () => {
        elements.cvImage.classList.add('ready');
        drawCvOverlay(frame);
    };
    elements.cvImage.src = `data:image/jpeg;base64,${frame.annotated_b64}`;

    // Detections list
    const dets = frame.detections || [];
    if (dets.length === 0) {
        elements.cvDetList.innerHTML = '<li class="cv-det-empty">no detections</li>';
    } else {
        elements.cvDetList.innerHTML = '';
        dets.forEach(d => {
            const li = document.createElement('li');
            if (d.in_path) li.classList.add('in-path');
            const conf = (d.confidence * 100).toFixed(0);
            li.innerHTML = `<span>${d.class_name}</span><span>${conf}% ${d.in_path ? '⚠' : ''}</span>`;
            elements.cvDetList.appendChild(li);
        });
    }
}

function drawCvOverlay(frame) {
    const canvas = elements.cvOverlay;
    const img = elements.cvImage;
    if (!img.complete || !img.naturalWidth) return;

    // Match canvas pixel size to the *rendered* image size, not the natural size,
    // so the overlay aligns to what the user sees (object-fit: contain).
    const rect = img.getBoundingClientRect();
    const parentRect = canvas.parentElement.getBoundingClientRect();
    const offsetX = rect.left - parentRect.left;
    const offsetY = rect.top - parentRect.top;

    canvas.width = parentRect.width;
    canvas.height = parentRect.height;
    const ctx = canvas.getContext('2d');
    ctx.clearRect(0, 0, canvas.width, canvas.height);

    // Transform image-space coords (from detector / corridor) to canvas coords
    const sx = rect.width / frame.image_w;
    const sy = rect.height / frame.image_h;
    const tx = (x) => offsetX + x * sx;
    const ty = (y) => offsetY + y * sy;

    // Corridor triangle
    const corridor = cv.currentBatch.corridor;
    if (corridor) {
        const [blx, bly] = corridor.bottom_left;
        const [brx, bry] = corridor.bottom_right;
        const [apx, apy] = corridor.apex;

        ctx.beginPath();
        ctx.moveTo(tx(blx), ty(bly));
        ctx.lineTo(tx(brx), ty(bry));
        ctx.lineTo(tx(apx), ty(apy));
        ctx.closePath();

        // Fill semi-transparent tint (red if alarming, green otherwise)
        const anyInPath = (frame.detections || []).some(d => d.in_path);
        ctx.fillStyle = anyInPath ? 'rgba(255, 51, 85, 0.15)' : 'rgba(0, 255, 136, 0.10)';
        ctx.fill();

        // Outline
        ctx.strokeStyle = anyInPath ? '#ff3355' : '#00ff88';
        ctx.lineWidth = 2;
        ctx.stroke();

        // Horizon line
        ctx.beginPath();
        ctx.moveTo(tx(0), ty(apy));
        ctx.lineTo(tx(frame.image_w), ty(apy));
        ctx.strokeStyle = 'rgba(255, 255, 255, 0.25)';
        ctx.lineWidth = 1;
        ctx.setLineDash([4, 4]);
        ctx.stroke();
        ctx.setLineDash([]);
    }

    // Foot points (bottom-center of each bbox)
    (frame.detections || []).forEach(d => {
        if (!d.foot) return;
        const [fx, fy] = d.foot;
        ctx.beginPath();
        ctx.arc(tx(fx), ty(fy), 5, 0, 2 * Math.PI);
        ctx.fillStyle = d.in_path ? '#ff3355' : '#00ff88';
        ctx.strokeStyle = '#ffffff';
        ctx.lineWidth = 1.5;
        ctx.fill();
        ctx.stroke();
    });
}

function handleLoraUpdate(lora) {
    if (!lora) return;
    const last = lora.last;
    const parts = [
        `TX #${lora.tx_count} / ERR ${lora.err_count}`,
    ];
    if (last) {
        parts.push(`${last.ok ? '✓' : '✗'} ${last.payload_bytes}B  ${last.reason}`);
        parts.push(last.payload_preview);
    }
    elements.cvLora.textContent = parts.join('\n');
}

async function updateCorridorParams() {
    const payload = {
        vessel_width_m: parseFloat(elements.cpWidth.value),
        camera_fov_deg: parseFloat(elements.cpFov.value),
        horizon_y_frac: parseFloat(elements.cpHorizon.value),
    };
    elements.cpWidthVal.textContent = payload.vessel_width_m.toFixed(1);
    elements.cpFovVal.textContent = Math.round(payload.camera_fov_deg);
    elements.cpHorizonVal.textContent = payload.horizon_y_frac.toFixed(2);
    try {
        const r = await fetch('/api/cv/params', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify(payload),
        });
        if (r.ok) {
            cv.params = await r.json();
            // Redraw corridor with new params on next batch; the currently-displayed
            // batch has its corridor baked in — recompute locally for instant feedback.
            if (cv.currentBatch) {
                recomputeCorridorClientSide();
                renderCurrentFrame();
            }
        }
    } catch (e) {
        console.warn('Failed to update corridor params:', e);
    }
}

function recomputeCorridorClientSide() {
    // Mirror core/obstacle_detector.build_corridor() so slider feedback is instant.
    const { vessel_width_m, camera_fov_deg, horizon_y_frac, near_distance_m } = cv.params;
    const W = cv.currentBatch.image_w, H = cv.currentBatch.image_h;
    const fov = camera_fov_deg * Math.PI / 180;
    const fx = (W / 2) / Math.tan(fov / 2);
    const halfWPx = fx * (vessel_width_m / 2) / near_distance_m;
    const cx = W / 2, yh = horizon_y_frac * H;
    cv.currentBatch.corridor = {
        image_w: W, image_h: H,
        bottom_left: [cx - halfWPx, H],
        bottom_right: [cx + halfWPx, H],
        apex: [cx, yh],
    };
}

async function acknowledgeObstacle() {
    try {
        const r = await fetch('/api/obstacle/acknowledge', { method: 'POST' });
        if (r.ok) showToast('Acknowledged', 'Obstacle alarm cleared', 'success');
        else {
            const err = await r.json();
            showToast('Error', err.detail || 'Failed to acknowledge', 'error');
        }
    } catch (e) {
        showToast('Error', 'Failed to acknowledge obstacle', 'error');
    }
}

// =============================================================================
// UI Update Functions
// =============================================================================

function updateConnectionUI(connected) {
    elements.connectionBadge.classList.toggle('connected', connected);
    elements.connectionBadge.querySelector('.status-text').textContent = 
        connected ? 'Connected' : 'Disconnected';
}

function updateModeUI(mode) {
    const isEmergency = mode === 'emergency';
    
    elements.modeCard.classList.toggle('emergency', isEmergency);
    elements.systemMode.textContent = mode.toUpperCase();
    
    // Disable harbor selection in emergency mode
    elements.harborSelect.disabled = isEmergency;
}

function updateFuelUI(fuel) {
    const isLow = fuel.is_low;
    
    elements.fuelLevel.classList.toggle('low', isLow);
    elements.fuelText.classList.toggle('low', isLow);
    elements.fuelText.textContent = isLow ? 'LOW FUEL' : 'NORMAL';
}

function updateGPSUI(gps) {
    // Status
    elements.gpsStatus.textContent = gps.valid ? 'Valid Fix' : 'No Fix';
    elements.gpsStatus.classList.toggle('valid', gps.valid);
    elements.gpsStatus.classList.toggle('invalid', !gps.valid);
    
    // Position
    if (gps.latitude && gps.longitude) {
        elements.gpsPosition.textContent = 
            `${gps.latitude.toFixed(5)}, ${gps.longitude.toFixed(5)}`;
    } else {
        elements.gpsPosition.textContent = '---, ---';
    }
    
    // Speed
    elements.gpsSpeed.textContent = gps.speed_knots ? 
        `${gps.speed_knots.toFixed(1)} kts` : '--- kts';
    
    // Heading
    elements.gpsHeading.textContent = gps.heading ? 
        `${gps.heading.toFixed(0)}°` : '---°';
    
    // Satellites
    elements.gpsSatellites.textContent = gps.satellites || '0';
}

function updateNavigationUI(nav, seaRouting = null) {
    if (nav.destination) {
        elements.navDestination.textContent = nav.destination.name;
        elements.navDestination.classList.add('active');
        elements.navMetrics.style.display = 'flex';
        
        // Use sea route distance if available, otherwise straight-line
        if (seaRouting?.route?.is_valid) {
            elements.navDistance.textContent = seaRouting.route.total_distance_km.toFixed(1);
            
            // Show guidance to next waypoint if available
            if (seaRouting.guidance?.navigation) {
                elements.navBearing.textContent = seaRouting.guidance.navigation.bearing.toFixed(0);
                elements.navCardinal.textContent = `° ${seaRouting.guidance.navigation.cardinal}`;
            } else {
                elements.navBearing.textContent = nav.destination.bearing.toFixed(0);
                elements.navCardinal.textContent = `° ${nav.destination.cardinal_direction}`;
            }
        } else {
            elements.navDistance.textContent = nav.destination.distance_km.toFixed(2);
            elements.navBearing.textContent = nav.destination.bearing.toFixed(0);
            elements.navCardinal.textContent = `° ${nav.destination.cardinal_direction}`;
        }
    } else {
        elements.navDestination.textContent = 'No destination selected';
        elements.navDestination.classList.remove('active');
        elements.navMetrics.style.display = 'none';
    }
}

function updateTerrainUI(seaRouting) {
    // Update GPS card to show terrain type
    const terrainEl = document.getElementById('gpsTerrain');
    if (terrainEl) {
        const terrainText = seaRouting.is_on_sea ? 'Sea' : 'Land';
        if (terrainEl.textContent !== terrainText) {
            terrainEl.textContent = terrainText;
        }
        terrainEl.classList.toggle('warning', !seaRouting.is_on_sea);
    }
}

function updateEmbarkationUI(embarkation, isOnSea) {
    const embarkSection = document.getElementById('embarkationSection');
    if (!embarkSection) return;
    
    // Simple logic: show if required, hide if not
    const shouldShow = embarkation && embarkation.required === true;
    
    if (shouldShow) {
        // Show and update values
        if (!embarkationVisible) {
            embarkationVisible = true;
            embarkSection.style.display = 'block';
            void embarkSection.offsetHeight;
            embarkSection.classList.add('visible');
        }
        
        // Always update values
        const harborEl = document.getElementById('embarkHarbor');
        const distEl = document.getElementById('embarkDistance');
        const bearingEl = document.getElementById('embarkBearing');
        
        if (harborEl) harborEl.textContent = embarkation.harbor || '--';
        if (distEl) distEl.textContent = (embarkation.distance_km?.toFixed(1) || '--');
        if (bearingEl) bearingEl.textContent = `${embarkation.bearing?.toFixed(0) || '--'}° ${embarkation.cardinal || ''}`;
    } else {
        // Hide
        if (embarkationVisible) {
            embarkationVisible = false;
            embarkSection.classList.remove('visible');
            setTimeout(() => {
                if (!embarkationVisible) {
                    embarkSection.style.display = 'none';
                }
            }, 300);
        }
    }
}

function highlightEmbarkationHarbor(harborName) {
    // Add special highlight to embarkation harbor marker
    if (harborName && harborMarkers[harborName]) {
        const icon = L.divIcon({
            className: 'harbor-marker embarkation',
            iconSize: [18, 18],
            iconAnchor: [9, 9]
        });
        harborMarkers[harborName].setIcon(icon);
    }
}

function updateNearestUI(harbors) {
    elements.nearestList.innerHTML = '';
    
    if (!harbors || harbors.length === 0) {
        elements.nearestList.innerHTML = 
            '<li class="nearest-item empty">Waiting for GPS...</li>';
        return;
    }
    
    harbors.forEach(h => {
        const li = document.createElement('li');
        li.className = 'nearest-item';
        li.innerHTML = `
            <span class="harbor-name">${h.name}</span>
            <span class="harbor-distance">${h.distance_km.toFixed(2)} km</span>
        `;
        elements.nearestList.appendChild(li);
    });
}

function populateHarborDropdown(harbors) {
    elements.harborSelect.innerHTML = '<option value="">Select Harbor...</option>';
    
    harbors.forEach(harbor => {
        const option = document.createElement('option');
        option.value = harbor.name;
        option.textContent = harbor.name;
        elements.harborSelect.appendChild(option);
    });
    
    state.harbors = harbors;
}

// =============================================================================
// Toast Notifications
// =============================================================================

function showToast(title, message, type = 'info') {
    const toast = document.createElement('div');
    toast.className = `toast ${type}`;
    toast.innerHTML = `
        <div class="toast-title">${title}</div>
        <div class="toast-message">${message}</div>
    `;
    
    elements.toastContainer.appendChild(toast);
    
    setTimeout(() => {
        toast.classList.add('removing');
        setTimeout(() => toast.remove(), 300);
    }, CONFIG.TOAST_DURATION);
}

// =============================================================================
// API Calls
// =============================================================================

async function fetchHarbors() {
    try {
        const response = await fetch('/api/harbors');
        const harbors = await response.json();
        populateHarborDropdown(harbors);
        loadHarborMarkers(harbors);
    } catch (error) {
        console.error('Failed to fetch harbors:', error);
        showToast('Error', 'Failed to load harbors', 'error');
    }
}

async function selectHarbor(harborName) {
    try {
        const response = await fetch('/api/harbor/select', {
            method: 'POST',
            headers: { 'Content-Type': 'application/json' },
            body: JSON.stringify({ harbor_name: harborName })
        });
        
        if (!response.ok) {
            const error = await response.json();
            showToast('Error', error.detail || 'Failed to select harbor', 'error');
            elements.harborSelect.value = '';
        }
    } catch (error) {
        console.error('Failed to select harbor:', error);
        showToast('Error', 'Failed to select harbor', 'error');
    }
}

async function clearHarborSelection() {
    try {
        await fetch('/api/harbor/clear', { method: 'POST' });
        elements.harborSelect.value = '';
    } catch (error) {
        console.error('Failed to clear harbor:', error);
    }
}

async function acknowledgeEmergency() {
    try {
        const response = await fetch('/api/emergency/acknowledge', { method: 'POST' });
        
        if (response.ok) {
            showToast('Success', 'Emergency mode cleared', 'success');
        } else {
            const error = await response.json();
            showToast('Error', error.detail || 'Failed to acknowledge', 'error');
        }
    } catch (error) {
        console.error('Failed to acknowledge emergency:', error);
        showToast('Error', 'Failed to acknowledge emergency', 'error');
    }
}

// =============================================================================
// Local Planner (DWA)
// =============================================================================

const DECISION_TEXT = {
    idle:   'IDLE',
    follow: 'FOLLOW',
    avoid:  'AVOID',
    hold:   'HOLD',
    error:  'ERROR',
};

function handleLocalPlanUpdate(plan) {
    // planner.latest was already captured at the top of handleStateUpdate
    // so the navigation block could splice it into the global route.
    updatePlannerSidebar(plan);
    updatePlannerMapLayers(plan);
    drawRadar(plan);
}

function updatePlannerSidebar(plan) {
    const b = elements.plannerBadge;
    if (!plan || !plan.has_plan) {
        const dec = (plan && plan.decision) || 'idle';
        b.className = `planner-badge ${dec}`;
        b.textContent = DECISION_TEXT[dec] || 'IDLE';
        elements.plannerVel.textContent       = '--- m/s';
        elements.plannerOmega.textContent     = '---°/s';
        elements.plannerClearance.textContent = '--- m';
        elements.plannerReason.textContent    = plan?.last_error || '—';
        return;
    }
    const dec = plan.decision || 'idle';
    b.className = `planner-badge ${dec}`;
    b.textContent = DECISION_TEXT[dec] || dec.toUpperCase();

    const chosen = plan.plan?.chosen || {};
    const stats  = plan.plan?.stats  || {};
    elements.plannerVel.textContent =
        (chosen.v_ms !== undefined ? chosen.v_ms.toFixed(2) : '---') + ' m/s';
    elements.plannerOmega.textContent =
        (chosen.omega_deg_s !== undefined ? chosen.omega_deg_s.toFixed(1) : '---') + '°/s';
    elements.plannerClearance.textContent =
        (stats.min_clearance_m !== undefined ? stats.min_clearance_m.toFixed(1) : '---') + ' m';
    elements.plannerReason.textContent = plan.plan?.reason || plan.decision || '—';
}

function updatePlannerMapLayers(plan) {
    if (!map) return;

    // Note: the local plan's chosen trajectory is no longer drawn as a
    // free-floating overlay — drawSeaRoute() splices it into the global
    // route polyline (and overlays just the local section in the
    // decision color). This function only manages the obstacle markers.

    if (plannerObstacleLayer) { map.removeLayer(plannerObstacleLayer); plannerObstacleLayer = null; }
    if (!plan || !plan.has_plan) return;

    const obs = plan.obstacles_latlon || [];
    if (obs.length) {
        plannerObstacleLayer = L.layerGroup();
        obs.forEach(o => {
            L.circleMarker([o.lat, o.lon], {
                radius: 5,
                color: '#ff3355',
                fillColor: '#ff3355',
                fillOpacity: 0.85,
                weight: 1,
            }).addTo(plannerObstacleLayer);
        });
        plannerObstacleLayer.addTo(map);
    }
}

function drawRadar(plan) {
    const canvas = elements.plannerRadar;
    if (!canvas) return;

    // Match canvas pixel size to displayed size (HiDPI-friendly).
    const dpr = window.devicePixelRatio || 1;
    const rect = canvas.getBoundingClientRect();
    if (rect.width === 0 || rect.height === 0) return;
    canvas.width  = Math.floor(rect.width  * dpr);
    canvas.height = Math.floor(rect.height * dpr);

    const ctx = canvas.getContext('2d');
    ctx.setTransform(1, 0, 0, 1, 0, 0);
    ctx.scale(dpr, dpr);
    ctx.clearRect(0, 0, rect.width, rect.height);

    // Frame: +x_forward up, +y_lateral right. Origin near bottom-center.
    const W = rect.width, H = rect.height;
    const ox = W / 2;
    const oy = H - 16;

    // Determine scale: fit (trajectory + obstacles) into pixel space.
    // The GOAL is intentionally excluded — it can be 2+ km away, which
    // would shrink near obstacles to subpixel size and hide them under
    // the vessel marker. The goal arrow gets clamped to canvas edges
    // when out of range.
    //
    // We also cap at the planner's obstacle gate range (~80 m) so the
    // radar stays a useful tactical view.
    const RADAR_MIN_RANGE_M = 20;
    const RADAR_MAX_RANGE_M = 100;
    let maxRange = RADAR_MIN_RANGE_M;
    const trajectoryVF = plan?.plan?.trajectory || [];
    trajectoryVF.forEach(p => {
        const r = Math.hypot(p[0], p[1]);
        if (r > maxRange) maxRange = r;
    });
    (plan?.plan?.obstacles || []).forEach(o => {
        const r = Math.hypot(o.x, o.y);
        if (r > maxRange) maxRange = r;
    });
    maxRange = Math.min(RADAR_MAX_RANGE_M, Math.max(RADAR_MIN_RANGE_M, maxRange * 1.2));
    const goalVF = plan?.plan?.goal_vessel_frame;

    const availableHeight = oy - 8;             // top margin = 8 px
    const availableWidth  = W / 2 - 8;
    const pxPerM = Math.min(availableHeight / maxRange,
                            availableWidth  / maxRange);

    const toCanvas = (x_fwd, y_lat) => {
        return [ox + y_lat * pxPerM, oy - x_fwd * pxPerM];
    };

    // Background: range rings every 10 m (or 1/4 of range, whichever cleaner)
    const ringStep = niceRingStep(maxRange);
    ctx.strokeStyle = '#1a1a1a';
    ctx.lineWidth = 1;
    for (let r = ringStep; r <= maxRange; r += ringStep) {
        ctx.beginPath();
        ctx.arc(ox, oy, r * pxPerM, Math.PI, 2 * Math.PI);
        ctx.stroke();
    }
    // Range labels
    ctx.fillStyle = '#555';
    ctx.font = '10px JetBrains Mono, monospace';
    for (let r = ringStep; r <= maxRange; r += ringStep) {
        ctx.fillText(`${r}m`, ox + r * pxPerM + 2, oy - 2);
    }
    // Heading axis (straight ahead)
    ctx.strokeStyle = '#222';
    ctx.setLineDash([3, 4]);
    ctx.beginPath();
    ctx.moveTo(ox, oy);
    ctx.lineTo(ox, 4);
    ctx.stroke();
    ctx.setLineDash([]);

    if (!plan || !plan.has_plan || !plan.plan) {
        // "no plan" message
        ctx.fillStyle = '#666';
        ctx.font = '11px Inter, sans-serif';
        ctx.fillText('No active plan', 12, H / 2);
        return;
    }

    // Draw decimated DWA candidates (greyed, behind chosen)
    const cands = plan.plan.candidates || [];
    cands.forEach(c => {
        const [cx, cy] = toCanvas(c.end_xy[0], c.end_xy[1]);
        ctx.fillStyle = c.feasible ? 'rgba(0, 170, 255, 0.18)' : 'rgba(120, 120, 120, 0.12)';
        ctx.beginPath();
        ctx.arc(cx, cy, 2, 0, 2 * Math.PI);
        ctx.fill();
    });

    // Chosen trajectory
    const traj = plan.plan.trajectory || [];
    if (traj.length >= 2) {
        const decisionColor = plan.decision === 'avoid' ? '#ffaa00'
                           : plan.decision === 'hold'  ? '#ff3355'
                           : '#00aaff';
        ctx.strokeStyle = decisionColor;
        ctx.lineWidth = 2;
        ctx.beginPath();
        for (let i = 0; i < traj.length; i++) {
            const [cx, cy] = toCanvas(traj[i][0], traj[i][1]);
            if (i === 0) ctx.moveTo(cx, cy);
            else         ctx.lineTo(cx, cy);
        }
        ctx.stroke();
    }

    // Obstacles
    (plan.plan.obstacles || []).forEach(o => {
        const [cx, cy] = toCanvas(o.x, o.y);
        ctx.fillStyle = '#ff3355';
        ctx.beginPath();
        ctx.arc(cx, cy, 4, 0, 2 * Math.PI);
        ctx.fill();
        // Safety ring (visual hint of safety_radius_m). The actual
        // safety radius lives on the server; for now we show a fixed
        // 4 m inflation matching the default config.
        ctx.strokeStyle = 'rgba(255, 51, 85, 0.45)';
        ctx.lineWidth = 1;
        ctx.beginPath();
        ctx.arc(cx, cy, 4 * pxPerM, 0, 2 * Math.PI);
        ctx.stroke();
    });

    // Goal arrow
    if (goalVF) {
        const goalPx = toCanvas(goalVF[0], goalVF[1]);
        // Clamp goal to the canvas edge if it's far
        const gx = Math.max(2, Math.min(W - 2, goalPx[0]));
        const gy = Math.max(2, Math.min(H - 2, goalPx[1]));
        ctx.fillStyle = '#ffaa00';
        ctx.beginPath();
        ctx.arc(gx, gy, 4, 0, 2 * Math.PI);
        ctx.fill();
        // Line from vessel to goal direction
        ctx.strokeStyle = 'rgba(255, 170, 0, 0.5)';
        ctx.setLineDash([2, 4]);
        ctx.beginPath();
        ctx.moveTo(ox, oy);
        ctx.lineTo(gx, gy);
        ctx.stroke();
        ctx.setLineDash([]);
    }

    // Vessel marker (origin)
    ctx.fillStyle = '#00aaff';
    ctx.beginPath();
    ctx.arc(ox, oy, 5, 0, 2 * Math.PI);
    ctx.fill();
    ctx.strokeStyle = '#ffffff';
    ctx.lineWidth = 1;
    ctx.stroke();
}

function niceRingStep(maxRange) {
    if (maxRange <= 30)  return 5;
    if (maxRange <= 80)  return 10;
    if (maxRange <= 200) return 25;
    return 50;
}

// =============================================================================
// Event Listeners
// =============================================================================

function setupEventListeners() {
    // Harbor selection
    elements.harborSelect.addEventListener('change', (e) => {
        const harborName = e.target.value;
        if (harborName) {
            selectHarbor(harborName);
        }
    });
    
    // Clear harbor button
    elements.clearHarborBtn.addEventListener('click', clearHarborSelection);
    
    // Emergency acknowledge button
    elements.acknowledgeBtn.addEventListener('click', acknowledgeEmergency);

    // CV corridor sliders (live update on input)
    ['cpWidth', 'cpFov', 'cpHorizon'].forEach(id => {
        elements[id].addEventListener('input', updateCorridorParams);
    });

    // Obstacle acknowledge
    elements.cvAckBtn.addEventListener('click', acknowledgeObstacle);

    // Redraw overlay on resize (image fit changes)
    window.addEventListener('resize', () => {
        if (cv.currentBatch) {
            const frame = cv.currentBatch.frames[cv.frameIndex];
            if (frame) drawCvOverlay(frame);
        }
        if (planner.latest) drawRadar(planner.latest);
    });
}

// =============================================================================
// Initialization
// =============================================================================

async function init() {
    console.log('Initializing ShipRouter...');
    
    // Initialize map
    initMap();
    
    // Setup event listeners
    setupEventListeners();
    
    // Fetch harbors
    await fetchHarbors();
    
    // Connect WebSocket
    connectWebSocket();
    
    console.log('ShipRouter initialized');
}

// Start the application
document.addEventListener('DOMContentLoaded', init);
"""
ShipRouter Configuration
All configurable parameters in one place
"""

from pathlib import Path

# =============================================================================
# PATHS
# =============================================================================
BASE_DIR = Path(__file__).parent.parent
DATASET_DIR = BASE_DIR / "dataset"
HARBORS_CSV = DATASET_DIR / "harbors.csv"
 
# =============================================================================
# SERIAL COMMUNICATION]
# =============================================================================
#SERIAL_PORT = "/tmp/ttyVUSB0" #emulation
SERIAL_PORT = "/dev/ttyACM0"
SERIAL_BAUDRATE = 115200
SERIAL_TIMEOUT = 1.0  # seconds

# =============================================================================
# TIMING
# =============================================================================
FUEL_DEBOUNCE_SECONDS = 2.0  # Low fuel must persist this long to trigger emergency
UPDATE_INTERVAL_SECONDS = 0.5  # Navigation recalculation interval

# =============================================================================
# NAVIGATION
# =============================================================================
EARTH_RADIUS_KM = 6371.0
TOP_N_HARBORS = 3  # Number of nearest harbors to return

# A waypoint counts as "reached" once the vessel is within this radius.
# Waypoint progress is MONOTONIC — once reached, a waypoint stays reached, so
# the vessel can never re-target an earlier waypoint it already cleared (that
# non-monotonic behaviour caused the planner to oscillate between two points).
WAYPOINT_ARRIVAL_RADIUS_KM = 0.5

# =============================================================================
# FUEL STATUS CODES
# =============================================================================
class FuelStatus:
    NORMAL = 1
    LOW = 0

# =============================================================================
# SYSTEM MODES
# =============================================================================
class SystemMode:
    NORMAL = "normal"
    EMERGENCY = "emergency"

# =============================================================================
# CONNECTION STATUS
# =============================================================================
class ConnectionStatus:
    CONNECTED = "connected"
    DISCONNECTED = "disconnected"
    UNKNOWN = "unknown"

# =============================================================================
# SERVER
# =============================================================================
SERVER_HOST = "0.0.0.0"
SERVER_PORT = 8000

# =============================================================================
# COMPUTER VISION / LOCAL TENSORRT INFERENCE
# =============================================================================
# v2 runs YOLOv11m inference locally on the Jetson Orin Nano via TensorRT.
# Engine is built once by tools/build_trt_engine.py and lives in models/.
TRT_ENGINE_PATH = BASE_DIR / "models" / "yolo11m_lars_phase1.engine"
TRT_DEVICE = 0                    # CUDA device index
TRT_IMGSZ = 1280                  # must match engine build
TRT_BATCH_SIZE = 5                # must match engine build
TRT_HALF = True                   # FP16 inference (matches engine precision)
TRT_CONF_THRESHOLD = 0.25         # detection confidence
TRT_IOU_THRESHOLD = 0.5           # NMS IoU
TRT_ANNOTATED_JPEG_QUALITY = 85   # quality for annotated frames sent to UI

# Test-image source for the synthetic camera. The non-lite v2 reuses the
# validation set bundled with shiprouter_ai/deploy/ via a symlink in repo
# root, so we don't duplicate ~30 MB of JPEGs.
CV_IMAGE_DIR = BASE_DIR / "test_images"
# CV_BATCH_SIZE is locked to the TRT engine's static batch dimension
# (TRT_BATCH_SIZE) — the engine is compiled for exactly this many images.
# Changing it requires rebuilding the engine via tools/build_trt_engine.py.
CV_BATCH_SIZE = 5                 # images per inference call (== TRT_BATCH_SIZE)
# Cadence, tuned for on-edge inference: a batch tick costs ~0.5 s, the loop
# sleeps CV_BATCH_INTERVAL_SECONDS after it, so a fresh batch lands roughly
# every ~1.0 s. The UI then plays that batch's CV_BATCH_SIZE frames at
# CV_PREVIEW_FPS — 5 frames / 5 fps = 1.0 s — giving a near-seamless preview.
CV_BATCH_INTERVAL_SECONDS = 0.5   # sleep between batches (period ~= tick + this)
CV_PREVIEW_FPS = 5.0              # UI annotated-frame playback rate

# Corridor geometry defaults (adjustable at runtime via /api/cv/params)
CORRIDOR_VESSEL_WIDTH_M = 5.0     # physical width of the safe corridor
CORRIDOR_CAMERA_FOV_DEG = 60.0    # horizontal field of view
CORRIDOR_HORIZON_Y_FRAC = 0.55    # vertical position of horizon (0=top, 1=bottom)
CORRIDOR_NEAR_DISTANCE_M = 15.0   # distance (m) represented at the bottom of the frame
                                   # (camera mounted ~2m above water sees ~10-20m at the bottom edge)

# Obstacle alarm (mirrors fuel debounce pattern; scale is batch-based not seconds)
OBSTACLE_DEBOUNCE_BATCHES = 1     # consecutive batches with in-path object before alarm
OBSTACLE_CLEAR_BATCHES = 2        # consecutive clean batches to clear automatically
OBSTACLE_MIN_CONFIDENCE = 0.35    # detection confidence threshold

# =============================================================================
# LOCAL PLANNER (Dynamic Window Approach)
# =============================================================================
# DWA runs at LOCAL_PLANNER_HZ, sampling (v, omega) commands in the dynamic
# window defined by current velocity + accel limits, rolls each candidate
# out for DWA_HORIZON_S seconds, and scores by (heading-to-goal,
# clearance, velocity). Output is advisory: a recommended (v, omega), a
# short trajectory, and a decision label ("follow"/"avoid"/"hold").
LOCAL_PLANNER_HZ = 5.0            # planning frequency
DWA_HORIZON_S = 6.0               # rollout window per candidate
DWA_DT_S = 0.5                    # rollout integration step
DWA_V_SAMPLES = 7                 # velocity samples in dynamic window
DWA_OMEGA_SAMPLES = 21            # angular-velocity samples
DWA_W_HEADING = 1.0               # weight: align with goal heading
DWA_W_CLEARANCE = 1.6             # weight: clearance from obstacles
DWA_W_VELOCITY = 0.4              # weight: prefer higher speed
DWA_OBSTACLE_GATE_RANGE_M = 80.0  # ignore obstacles beyond this range

# Visualization-only trajectory length on the map. The honest DWA rollout
# is HORIZON_S * chosen_v meters (~3 m when the planner slows to dodge),
# which disappears at marine-map zooms. The viz trajectory replays the
# chosen omega forward by VIZ_DISTANCE_M using a "preview speed" so the
# deflection is visible. The radar still shows the honest rollout.
DWA_VIZ_DISTANCE_M = 150.0        # extended-rollout length for map polyline
DWA_VIZ_MIN_SPEED_MS = 2.5        # floor for viz speed (= V_MAX/2 by default)

# Vessel kinematic limits (small marine craft defaults — override per hull)
VESSEL_V_MAX_MS = 15.0             # max forward speed (m/s) — ~10 kts
VESSEL_V_MIN_MS = 0.0
VESSEL_OMEGA_MAX_RAD = 0.6        # max yaw rate (rad/s) — ~34 deg/s
VESSEL_A_MAX_MS2 = 0.6            # max linear accel
VESSEL_ALPHA_MAX_RAD = 1.0        # max angular accel
VESSEL_SAFETY_RADIUS_M = 4.0      # clearance radius around obstacles
VESSEL_BEAM_M = 5.0               # vessel width; used by mini-radar viz

# =============================================================================
# EMULATION FEEDBACK (synthetic-GPS steering)
# =============================================================================
# When running the GPS-emulated firmware (HW_src/shiprouter_vessel_v2_GPSemul),
# the vessel position is synthetic. By default that firmware sails due north
# at a fixed speed, which makes the local planner look inert — the camera sees
# obstacles the vessel never actually steers around.
#
# With this enabled, the Jetson closes the loop: it integrates the DWA's
# advisory yaw-rate into an absolute compass course and sends the emulator a
# {"cmd":"nav","course":<deg>,"speed":<kn>} command each tick. The emulator
# then dead-reckons its synthetic GPS along that course, so the track on the
# map actually follows the planner.
#
# ALL translation (omega -> heading) happens here on the Jetson; the Arduino
# only receives the final course + speed. The real-GPS firmware ignores the
# "nav" command entirely (it only acts on "tx"), so leaving this on does not
# affect a real deployment — but set it False for production clarity.
EMULATION_FEEDBACK_ENABLED = True     # False on a vessel with a real GPS
EMULATION_FEEDBACK_HZ = 2.0           # nav-command rate to the emulator
EMULATION_MAX_TURN_DEG_PER_CMD = 12.0 # clamp on course change per command
EMULATION_MIN_SPEED_MS = 1.5          # keep the synthetic vessel moving even
                                       # when the DWA slows hard to "hold"
EMULATION_DEFAULT_COURSE_DEG = 0.0    # integrator seed if GPS heading unknown

# =============================================================================
# LoRa TELEMETRY (Arduino-mediated)
# =============================================================================
LORA_TX_INTERVAL_SECONDS = 10.0
LORA_MAX_PAYLOAD_BYTES = 55       # hard limit from E32 transparent mode
VESSEL_ID = 0x0001                # 2-byte placeholder; override per vessel

# =============================================================================
# OBSTACLE ALARM STATES
# =============================================================================
class ObstacleState:
    INACTIVE = "inactive"
    ACTIVE = "active"
    AWAITING_ACK = "awaiting_ack"

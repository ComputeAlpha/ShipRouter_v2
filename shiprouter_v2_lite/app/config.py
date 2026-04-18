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
# COMPUTER VISION / REMOTE AI INFERENCE
# =============================================================================
AI_WS_URL = "wss://shipai.saarcit360.in/ws/infer"
AI_WS_MAX_SIZE = 50 * 1024 * 1024  # 50 MB (matches server)
AI_WS_PING_INTERVAL = 30
AI_WS_PING_TIMEOUT = 60

CV_IMAGE_DIR = BASE_DIR / "test_images" / "scr_valid"
CV_BATCH_SIZE = 5                 # images per request (server cap = 5)
CV_BATCH_INTERVAL_SECONDS = 5.0   # one batch every 5s
CV_PREVIEW_FPS = 1.0              # UI rotates annotated frames at 1 fps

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

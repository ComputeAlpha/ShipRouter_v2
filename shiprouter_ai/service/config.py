"""
ShipRouter AI Service — Configuration
"""
from pathlib import Path

# ─── Paths ────────────────────────────────────────────────────────────────────
PROJECT_ROOT = Path.home() / "shiprouter_ai"
WEIGHTS_PATH = PROJECT_ROOT / "deploy" / "weights" / "yolo11m_lars_phase1.pt"

# ─── Server ───────────────────────────────────────────────────────────────────
HOST = "0.0.0.0"
PORT = 8888
WS_ENDPOINT = "/ws/infer"

# Public DNS (IT proxy routes shipai.saarcit360.in → server:8888)
PUBLIC_HOST = "shipai.saarcit360.in"
PUBLIC_WS_URL = f"wss://{PUBLIC_HOST}{WS_ENDPOINT}"

# ─── Inference ────────────────────────────────────────────────────────────────
DEVICE = 0                    # CUDA device index
IMGSZ = 1280                  # must match training resolution
CONF_THRESHOLD = 0.25         # detection confidence threshold
IOU_THRESHOLD = 0.5           # NMS IoU threshold
HALF = True                   # FP16 inference (faster, negligible accuracy loss)
MAX_BATCH_SIZE = 5            # max images per WebSocket message

# ─── Output ───────────────────────────────────────────────────────────────────
ANNOTATED_JPEG_QUALITY = 85   # quality for base64-encoded annotated images
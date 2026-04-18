"""
ShipRouter AI Service — FastAPI Application

WebSocket endpoint for batch marine object detection inference.

Protocol:
    Client → Server:  msgpack bytes = [jpeg_bytes_1, jpeg_bytes_2, ..., jpeg_bytes_N]
    Server → Client:  JSON = {
        "batch_id": "<uuid>",
        "count": N,
        "total_ms": 123.4,
        "results": [
            {
                "image_index": 0,
                "image_w": 1920,
                "image_h": 1080,
                "inference_ms": 24.5,
                "detections": [
                    {
                        "class_id": 0,
                        "class_name": "boat_ship",
                        "confidence": 0.87,
                        "bbox_xyxy": [100.0, 200.0, 400.0, 500.0],
                        "bbox_xywh_norm": [0.130, 0.324, 0.156, 0.278]
                    }, ...
                ],
                "annotated_b64": "<base64 JPEG>"
            }, ...
        ]
    }

Start:
    cd ~/shiprouter_ai/service
    uvicorn main:app --host 0.0.0.0 --port 8888
"""
from __future__ import annotations

import logging
import time
import uuid
from contextlib import asynccontextmanager
from dataclasses import asdict

import msgpack
from fastapi import FastAPI, WebSocket, WebSocketDisconnect
from fastapi.responses import JSONResponse

from config import HOST, PORT, MAX_BATCH_SIZE, PUBLIC_WS_URL
from inference import engine

# ─── Logging ──────────────────────────────────────────────────────────────────
logging.basicConfig(
    level=logging.INFO,
    format="%(asctime)s [%(name)s] %(levelname)s: %(message)s",
    datefmt="%Y-%m-%d %H:%M:%S",
)
logger = logging.getLogger("shiprouter.service")


# ─── App lifecycle ────────────────────────────────────────────────────────────
@asynccontextmanager
async def lifespan(app: FastAPI):
    """Load model at startup, release at shutdown."""
    logger.info("Starting ShipRouter AI Service")
    engine.load()
    logger.info(f"WebSocket endpoint: {PUBLIC_WS_URL}")
    yield
    logger.info("Shutting down ShipRouter AI Service")


app = FastAPI(
    title="ShipRouter AI Service",
    version="1.0.0",
    description="Marine object detection inference via WebSocket",
    lifespan=lifespan,
)


# ─── Health check (HTTP GET) ─────────────────────────────────────────────────
@app.get("/health")
async def health():
    """Quick liveness check — also useful for monitoring."""
    return JSONResponse({
        "status": "ok" if engine.ready else "loading",
        "model": str(engine.model.model_name) if engine.model else None,
        "classes": engine.class_names,
        "ws_endpoint": PUBLIC_WS_URL,
    })
98.7

# ─── WebSocket inference endpoint ────────────────────────────────────────────
@app.websocket("/ws/infer")
async def ws_infer(ws: WebSocket):
    """
    Accepts a WebSocket connection. Each message from the client is a
    msgpack-encoded list of JPEG byte arrays. The server runs inference
    and responds with a JSON object containing detections + annotated images.
    """
    await ws.accept()
    client = ws.client
    logger.info(f"Client connected: {client.host}:{client.port}")

    try:
        while True:
            # Receive raw bytes (msgpack-encoded)
            raw = await ws.receive_bytes()
            batch_id = str(uuid.uuid4())[:8]
            t_start = time.perf_counter()

            # Decode msgpack → list of JPEG byte buffers
            try:
                jpeg_list = msgpack.unpackb(raw, raw=True)
            except Exception as e:
                await ws.send_json({
                    "error": f"msgpack decode failed: {e}",
                    "batch_id": batch_id,
                })
                continue

            if not isinstance(jpeg_list, (list, tuple)):
                await ws.send_json({
                    "error": "Expected a list of JPEG byte arrays",
                    "batch_id": batch_id,
                })
                continue

            n = len(jpeg_list)
            if n == 0:
                await ws.send_json({
                    "error": "Empty batch",
                    "batch_id": batch_id,
                })
                continue

            if n > MAX_BATCH_SIZE:
                await ws.send_json({
                    "error": f"Batch too large: {n} > max {MAX_BATCH_SIZE}",
                    "batch_id": batch_id,
                })
                continue

            logger.info(f"[{batch_id}] Processing {n} images from {client.host}")

            # Run inference
            frame_results = engine.infer_batch(list(jpeg_list))

            total_ms = (time.perf_counter() - t_start) * 1000

            # Build response
            response = {
                "batch_id": batch_id,
                "count": n,
                "total_ms": round(total_ms, 1),
                "results": [asdict(fr) for fr in frame_results],
            }

            await ws.send_json(response)
            logger.info(
                f"[{batch_id}] Done — {n} images, "
                f"{sum(len(fr.detections) for fr in frame_results)} detections, "
                f"{total_ms:.0f}ms total"
            )

    except WebSocketDisconnect:
        logger.info(f"Client disconnected: {client.host}:{client.port}")
    except Exception as e:
        logger.error(f"WebSocket error: {e}", exc_info=True)
        try:
            await ws.close(code=1011, reason=str(e)[:120])
        except Exception:
            pass


# ─── Direct run ──────────────────────────────────────────────────────────────
if __name__ == "__main__":
    import uvicorn
    uvicorn.run(
        "main:app",
        host=HOST,
        port=PORT,
        log_level="info",
        ws_max_size=50 * 1024 * 1024,   # 50 MB max WS message (5 images)
    )
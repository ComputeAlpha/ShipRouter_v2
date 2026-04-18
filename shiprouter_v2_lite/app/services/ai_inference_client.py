"""
AI Inference Client
Async WebSocket client for the remote YOLOv11m inference service.

Wire format (frozen, matches shiprouter_ai/service):
  request:  msgpack([jpeg_bytes_1, ..., jpeg_bytes_N])   (N <= 5)
  response: JSON {"batch_id", "count", "total_ms", "results": [...]}
            each result has image_index, image_w, image_h, inference_ms,
            detections[{class_id, class_name, confidence, bbox_xyxy,
                        bbox_xywh_norm}], annotated_b64
"""

import asyncio
import json
import logging
from typing import Optional

import msgpack
import websockets

from ..config import (
    AI_WS_URL,
    AI_WS_MAX_SIZE,
    AI_WS_PING_INTERVAL,
    AI_WS_PING_TIMEOUT,
)

logger = logging.getLogger(__name__)


class AIInferenceClient:
    """
    Persistent async WebSocket client. One connection, many batches.
    Reconnects lazily — the next infer() call after a drop will reopen.
    """

    def __init__(
        self,
        url: str = AI_WS_URL,
        max_size: int = AI_WS_MAX_SIZE,
        ping_interval: int = AI_WS_PING_INTERVAL,
        ping_timeout: int = AI_WS_PING_TIMEOUT,
    ):
        self._url = url
        self._max_size = max_size
        self._ping_interval = ping_interval
        self._ping_timeout = ping_timeout
        self._ws = None
        self._lock = asyncio.Lock()

    async def _ensure_connected(self) -> None:
        # We track the connection ourselves: if _ws is set, assume it's alive
        # until a send/recv raises — then we null it and reconnect next call.
        if self._ws is not None:
            return
        logger.info(f"AI client connecting to {self._url}")
        self._ws = await websockets.connect(
            self._url,
            max_size=self._max_size,
            ping_interval=self._ping_interval,
            ping_timeout=self._ping_timeout,
        )
        logger.info("AI client connected")

    async def _drop(self) -> None:
        """Close and forget the current socket so next call reconnects."""
        ws = self._ws
        self._ws = None
        if ws is not None:
            try:
                await ws.close()
            except Exception:
                pass

    async def infer(self, jpeg_bytes_list: list[bytes], timeout: float = 30.0) -> dict:
        """
        Send a batch of JPEG bytes, return decoded JSON response.
        Returns {"error": "..."} on transient failures (caller keeps cadence).
        """
        if not jpeg_bytes_list:
            return {"results": [], "count": 0, "total_ms": 0.0, "batch_id": "empty"}

        async with self._lock:
            try:
                await self._ensure_connected()
            except Exception as e:
                logger.warning(f"AI client connect failed: {e}")
                return {"error": f"connect failed: {e}"}

            payload = msgpack.packb(jpeg_bytes_list, use_bin_type=True)
            try:
                await self._ws.send(payload)
                raw = await asyncio.wait_for(self._ws.recv(), timeout=timeout)
            except Exception as e:
                logger.warning(f"AI client send/recv failed: {e} — will reconnect")
                await self._drop()
                return {"error": f"send/recv failed: {e}"}

            try:
                resp = json.loads(raw)
            except Exception as e:
                return {"error": f"bad response: {e}"}

            if "error" in resp:
                logger.warning(f"AI service returned error: {resp['error']}")
            return resp

    async def close(self) -> None:
        await self._drop()

    @property
    def is_connected(self) -> bool:
        return self._ws is not None

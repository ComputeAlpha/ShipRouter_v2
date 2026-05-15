"""
CV Service
Async orchestrator for the LOCAL computer-vision pipeline.

Loop every CV_BATCH_INTERVAL_SECONDS:
  1. ImageFeeder yields CV_BATCH_SIZE JPEGs (synthetic camera for now)
  2. TRTInferenceEngine runs YOLOv11m locally on the Jetson via TensorRT
  3. Build a corridor polygon from current params + image dimensions
  4. Flag each detection in_path vs clear
  5. Feed the in-path count to ObstacleMonitor
  6. Store the annotated batch + alarm state on the service for the UI

The non-lite v2 swap from WebSocket-to-GPU-server inference is contained in
the import below: the rest of the service is unchanged.
"""

import asyncio
import logging
from dataclasses import dataclass, field
from datetime import datetime
from typing import Optional

from ..config import (
    CV_BATCH_INTERVAL_SECONDS,
    CV_BATCH_SIZE,
    OBSTACLE_MIN_CONFIDENCE,
)
from ..core import (
    CorridorParams,
    build_corridor,
    flag_detections,
    ObstacleMonitor,
)
from .trt_inference import TRTInferenceEngine
from .image_feeder import ImageFeeder

logger = logging.getLogger(__name__)


@dataclass
class CVBatch:
    """One batch of results, ready for the UI."""
    batch_id: str
    received_at: datetime
    total_ms: float
    image_w: int
    image_h: int
    corridor: dict          # CorridorPolygon.to_dict()
    frames: list[dict] = field(default_factory=list)
    # each frame: { filename, image_index, image_w, image_h, inference_ms,
    #               annotated_b64, detections: [...with in_path, foot] }
    in_path_count: int = 0

    def to_dict(self) -> dict:
        return {
            "batch_id": self.batch_id,
            "received_at": self.received_at.isoformat(),
            "total_ms": self.total_ms,
            "image_w": self.image_w,
            "image_h": self.image_h,
            "corridor": self.corridor,
            "frames": self.frames,
            "in_path_count": self.in_path_count,
        }


class CVService:
    def __init__(
        self,
        on_alarm_change: Optional[callable] = None,
        batch_interval: float = CV_BATCH_INTERVAL_SECONDS,
        min_confidence: float = OBSTACLE_MIN_CONFIDENCE,
    ):
        self._feeder = ImageFeeder()
        self._client = TRTInferenceEngine()
        self._monitor = ObstacleMonitor()
        self._params = CorridorParams()
        self._interval = batch_interval
        self._min_conf = min_confidence

        self._latest_batch: Optional[CVBatch] = None
        self._last_error: Optional[str] = None
        self._running = False
        self._task: Optional[asyncio.Task] = None
        self._on_alarm_change = on_alarm_change
        self._prev_alarm = False

    # -------- public API --------

    def start(self, loop: Optional[asyncio.AbstractEventLoop] = None) -> None:
        if self._running:
            return
        if self._feeder.count == 0:
            logger.warning("CV service: no test images loaded — loop will idle")
        self._running = True
        loop = loop or asyncio.get_event_loop()
        self._task = loop.create_task(self._run())
        logger.info(
            f"CV service started (batch every {self._interval}s, "
            f"{self._feeder.count} images)"
        )

    async def stop(self) -> None:
        self._running = False
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        await self._client.close()
        logger.info("CV service stopped")

    def get_params(self) -> CorridorParams:
        return self._params

    def set_params(self, patch: dict) -> CorridorParams:
        self._params = self._params.updated(patch)
        logger.info(f"Corridor params updated: {self._params.to_dict()}")
        return self._params

    def get_latest(self) -> Optional[CVBatch]:
        return self._latest_batch

    def get_monitor_state(self):
        return self._monitor.get_state()

    def acknowledge_obstacle(self) -> bool:
        result = self._monitor.acknowledge()
        if result:
            self._notify_alarm_change()
        return result

    def status(self) -> dict:
        return {
            "running": self._running,
            "batch_interval_s": self._interval,
            "images_loaded": self._feeder.count,
            "cursor": self._feeder.cursor,
            "ai_connected": self._client.is_connected,
            "last_error": self._last_error,
            "params": self._params.to_dict(),
            "monitor": self._monitor.get_state().to_dict(),
            "latest_batch_id": self._latest_batch.batch_id if self._latest_batch else None,
        }

    # -------- internals --------

    async def _run(self) -> None:
        while self._running:
            try:
                await self._tick()
            except Exception as e:
                self._last_error = str(e)
                logger.error(f"CV tick error: {e}")
            try:
                await asyncio.sleep(self._interval)
            except asyncio.CancelledError:
                break

    async def _tick(self) -> None:
        batch = self._feeder.next_batch()
        if not batch:
            return
        names = [name for name, _ in batch]
        jpegs = [data for _, data in batch]

        resp = await self._client.infer(jpegs)
        if "error" in resp:
            self._last_error = resp["error"]
            return
        self._last_error = None

        # Infer image dimensions from first result (all images in a batch
        # typically share dims here; we build one corridor).
        results = resp.get("results", [])
        if not results:
            return
        first = results[0]
        img_w = int(first.get("image_w", 0))
        img_h = int(first.get("image_h", 0))
        corridor = build_corridor(self._params, img_w, img_h)

        frames = []
        in_path_total = 0
        for r in results:
            idx = r.get("image_index", 0)
            name = names[idx] if idx < len(names) else f"img_{idx}"
            flagged = flag_detections(
                r.get("detections", []),
                corridor,
                min_confidence=self._min_conf,
            )
            in_path_total += sum(1 for d in flagged if d["in_path"])
            frames.append({
                "filename": name,
                "image_index": idx,
                "image_w": r.get("image_w", img_w),
                "image_h": r.get("image_h", img_h),
                "inference_ms": r.get("inference_ms", 0.0),
                "annotated_b64": r.get("annotated_b64", ""),
                "detections": flagged,
            })

        self._latest_batch = CVBatch(
            batch_id=resp.get("batch_id", ""),
            received_at=datetime.now(),
            total_ms=float(resp.get("total_ms", 0.0)),
            image_w=img_w,
            image_h=img_h,
            corridor=corridor.to_dict(),
            frames=frames,
            in_path_count=in_path_total,
        )

        self._monitor.update(in_path_total)
        self._notify_alarm_change()

    def _notify_alarm_change(self) -> None:
        alarming = self._monitor.is_alarming
        if alarming != self._prev_alarm and self._on_alarm_change is not None:
            try:
                self._on_alarm_change(alarming)
            except Exception as e:
                logger.error(f"on_alarm_change callback error: {e}")
        self._prev_alarm = alarming

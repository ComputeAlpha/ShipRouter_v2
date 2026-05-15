"""
Local TensorRT Inference Engine

Drop-in replacement for the WebSocket-based AIInferenceClient used by
shiprouter_v2_lite. Same async `infer(jpegs) -> dict` contract so CVService
needs only an import swap.

The engine file is built by tools/build_trt_engine.py and lives at
config.TRT_ENGINE_PATH. It already has the Ultralytics metadata header
prepended, so YOLO(engine_path) loads the right class names and stride.

Inference runs on the calling event loop's default executor — Ultralytics'
`predict()` is synchronous (and releases the GIL during CUDA calls), so a
single thread-pool worker keeps the loop responsive.
"""

from __future__ import annotations

import asyncio
import base64
import io
import logging
import time
import uuid
from dataclasses import asdict, dataclass, field
from pathlib import Path
from typing import Optional

import numpy as np
from PIL import Image

from ..config import (
    TRT_ANNOTATED_JPEG_QUALITY,
    TRT_BATCH_SIZE,
    TRT_CONF_THRESHOLD,
    TRT_DEVICE,
    TRT_ENGINE_PATH,
    TRT_HALF,
    TRT_IMGSZ,
    TRT_IOU_THRESHOLD,
)

logger = logging.getLogger(__name__)


# ─── Response shape (matches the old shiprouter_ai server contract) ─────────


@dataclass
class _Detection:
    class_id: int
    class_name: str
    confidence: float
    bbox_xyxy: list
    bbox_xywh_norm: list


@dataclass
class _FrameResult:
    image_index: int
    image_w: int
    image_h: int
    detections: list = field(default_factory=list)
    annotated_b64: str = ""
    inference_ms: float = 0.0


# ─── Engine wrapper ──────────────────────────────────────────────────────────


class TRTInferenceEngine:
    """
    Local YOLO inference via TensorRT. Loaded once; reused across batches.

    Public surface mirrors AIInferenceClient:
        await engine.infer(jpeg_bytes_list) -> dict
        engine.is_connected -> bool   (always True once loaded)
        await engine.close()
    """

    def __init__(
        self,
        engine_path: Path = TRT_ENGINE_PATH,
        device: int = TRT_DEVICE,
        imgsz: int = TRT_IMGSZ,
        conf: float = TRT_CONF_THRESHOLD,
        iou: float = TRT_IOU_THRESHOLD,
        half: bool = TRT_HALF,
        max_batch: int = TRT_BATCH_SIZE,
    ):
        self._engine_path = Path(engine_path)
        self._device = device
        self._imgsz = imgsz
        self._conf = conf
        self._iou = iou
        self._half = half
        self._max_batch = max_batch

        self._model = None  # lazy: created on first infer()
        self._class_names: list[str] = []
        self._load_lock = asyncio.Lock()
        self._last_error: Optional[str] = None

    # ── Lifecycle ──────────────────────────────────────────────────────────

    async def _ensure_loaded(self) -> None:
        if self._model is not None:
            return
        async with self._load_lock:
            if self._model is not None:
                return
            if not self._engine_path.exists():
                raise FileNotFoundError(
                    f"TRT engine not found at {self._engine_path}. "
                    f"Build it via tools/build_trt_engine.py."
                )
            # Importing ultralytics is heavy — keep it lazy.
            from ultralytics import YOLO

            logger.info(f"Loading TRT engine: {self._engine_path}")
            t0 = time.perf_counter()
            self._model = YOLO(str(self._engine_path), task="detect")
            self._class_names = list(self._model.names.values()) \
                if isinstance(self._model.names, dict) else list(self._model.names)
            load_ms = (time.perf_counter() - t0) * 1000

            # Warm up so the first real batch isn't slow.
            await asyncio.get_running_loop().run_in_executor(
                None, self._warmup
            )
            logger.info(
                f"TRT engine ready in {load_ms:.0f} ms — "
                f"{len(self._class_names)} classes: {self._class_names}"
            )

    def _warmup(self) -> None:
        dummy = np.zeros((self._imgsz, self._imgsz, 3), dtype=np.uint8)
        self._model.predict(
            source=[dummy] * self._max_batch,
            imgsz=self._imgsz, conf=self._conf, iou=self._iou,
            device=self._device, half=self._half, verbose=False,
        )

    async def close(self) -> None:
        """Release the model + CUDA memory."""
        self._model = None
        try:
            import torch
            torch.cuda.empty_cache()
        except Exception:
            pass

    @property
    def is_connected(self) -> bool:
        # CVService inspects this to decide whether to start a batch.
        return self._model is not None

    @property
    def class_names(self) -> list[str]:
        return list(self._class_names)

    # ── Inference ─────────────────────────────────────────────────────────

    async def infer(
        self,
        jpeg_bytes_list: list[bytes],
        timeout: float = 30.0,
    ) -> dict:
        """
        Run a batch. Mirrors the AI server's JSON response shape:
            {"batch_id", "count", "total_ms", "results": [FrameResult.to_dict()]}
        Returns {"error": "..."} on failure.
        """
        if not jpeg_bytes_list:
            return {"batch_id": "empty", "count": 0,
                    "total_ms": 0.0, "results": []}

        try:
            await self._ensure_loaded()
        except Exception as e:
            self._last_error = f"load failed: {e}"
            logger.exception("Failed to load TRT engine")
            return {"error": self._last_error}

        n = len(jpeg_bytes_list)
        if n > self._max_batch:
            return {"error": f"batch too large: {n} > {self._max_batch}"}

        loop = asyncio.get_running_loop()
        t_start = time.perf_counter()
        try:
            results = await asyncio.wait_for(
                loop.run_in_executor(None, self._infer_sync, jpeg_bytes_list),
                timeout=timeout,
            )
        except asyncio.TimeoutError:
            return {"error": f"inference timed out after {timeout}s"}
        except Exception as e:
            logger.exception("TRT inference failed")
            return {"error": f"inference failed: {e}"}

        total_ms = (time.perf_counter() - t_start) * 1000
        return {
            "batch_id": uuid.uuid4().hex[:8],
            "count": n,
            "total_ms": round(total_ms, 1),
            "results": [asdict(fr) for fr in results],
        }

    # ── Synchronous core (runs in executor) ─────────────────────────────

    def _infer_sync(self, jpeg_bytes_list: list[bytes]) -> list[_FrameResult]:
        pil_images: list[Optional[Image.Image]] = []
        for i, raw in enumerate(jpeg_bytes_list):
            try:
                pil_images.append(Image.open(io.BytesIO(raw)).convert("RGB"))
            except Exception as e:
                logger.warning(f"image {i} decode failed: {e}")
                pil_images.append(None)

        valid_indices = [i for i, im in enumerate(pil_images) if im is not None]
        valid_images = [pil_images[i] for i in valid_indices]

        yolo_results = []
        per_image_ms = 0.0
        if valid_images:
            t0 = time.perf_counter()
            yolo_results = self._model.predict(
                source=valid_images,
                imgsz=self._imgsz, conf=self._conf, iou=self._iou,
                device=self._device, half=self._half, verbose=False,
            )
            elapsed_ms = (time.perf_counter() - t0) * 1000
            per_image_ms = elapsed_ms / max(len(valid_images), 1)

        result_map: dict[int, object] = {
            idx: r for idx, r in zip(valid_indices, yolo_results)
        }

        out: list[_FrameResult] = []
        for i in range(len(jpeg_bytes_list)):
            if i not in result_map:
                out.append(_FrameResult(image_index=i, image_w=0, image_h=0))
                continue
            r = result_map[i]
            img = pil_images[i]
            iw, ih = img.size

            detections: list[dict] = []
            if r.boxes is not None and len(r.boxes) > 0:
                for b in r.boxes:
                    cid = int(b.cls.item())
                    conf = float(b.conf.item())
                    x1, y1, x2, y2 = b.xyxy[0].tolist()
                    cx = ((x1 + x2) / 2.0) / iw
                    cy = ((y1 + y2) / 2.0) / ih
                    nw = (x2 - x1) / iw
                    nh = (y2 - y1) / ih
                    detections.append(asdict(_Detection(
                        class_id=cid,
                        class_name=self._class_names[cid] if cid < len(self._class_names) else f"class{cid}",
                        confidence=round(conf, 4),
                        bbox_xyxy=[round(v, 1) for v in (x1, y1, x2, y2)],
                        bbox_xywh_norm=[round(v, 6) for v in (cx, cy, nw, nh)],
                    )))

            annotated_bgr = r.plot()
            annotated_rgb = annotated_bgr[:, :, ::-1]
            buf = io.BytesIO()
            Image.fromarray(annotated_rgb).save(
                buf, format="JPEG", quality=TRT_ANNOTATED_JPEG_QUALITY
            )
            b64 = base64.b64encode(buf.getvalue()).decode("ascii")

            out.append(_FrameResult(
                image_index=i,
                image_w=iw,
                image_h=ih,
                detections=detections,
                annotated_b64=b64,
                inference_ms=round(per_image_ms, 1),
            ))
        return out

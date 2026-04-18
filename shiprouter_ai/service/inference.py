"""
ShipRouter AI Service — Inference Engine

Loads the trained YOLOv11m model once at startup and provides a batch
inference method that accepts raw JPEG bytes and returns structured
detection results + annotated images.
"""
from __future__ import annotations

import base64
import io
import time
import logging
from dataclasses import dataclass, field

import numpy as np
from PIL import Image
from ultralytics import YOLO

from config import (
    WEIGHTS_PATH, DEVICE, IMGSZ, CONF_THRESHOLD,
    IOU_THRESHOLD, HALF, ANNOTATED_JPEG_QUALITY,
)

logger = logging.getLogger("shiprouter.inference")


@dataclass
class Detection:
    """Single detected object."""
    class_id: int
    class_name: str
    confidence: float
    bbox_xyxy: list[float]         # [x1, y1, x2, y2] pixel coords
    bbox_xywh_norm: list[float]    # [cx, cy, w, h] normalized 0-1


@dataclass
class FrameResult:
    """Inference result for one frame."""
    image_index: int
    image_w: int
    image_h: int
    detections: list[Detection] = field(default_factory=list)
    annotated_b64: str = ""        # base64 JPEG of annotated frame
    inference_ms: float = 0.0


class InferenceEngine:
    """Singleton-style model wrapper. Call load() once at startup."""

    def __init__(self):
        self.model: YOLO | None = None
        self.class_names: list[str] = []
        self.ready = False

    def load(self) -> None:
        """Load model weights and warm up."""
        logger.info(f"Loading model from {WEIGHTS_PATH}")
        assert WEIGHTS_PATH.exists(), f"Weights missing: {WEIGHTS_PATH}"

        self.model = YOLO(str(WEIGHTS_PATH))
        self.class_names = list(self.model.names.values())

        # Warm-up: single dummy inference to compile CUDA kernels
        dummy = np.zeros((640, 640, 3), dtype=np.uint8)
        self.model.predict(
            source=dummy, imgsz=IMGSZ, conf=CONF_THRESHOLD,
            device=DEVICE, verbose=False, half=HALF,
        )
        self.ready = True
        logger.info(
            f"Model ready — {len(self.class_names)} classes, "
            f"imgsz={IMGSZ}, device={DEVICE}, half={HALF}"
        )

    def infer_batch(self, jpeg_list: list[bytes]) -> list[FrameResult]:
        """
        Run inference on a list of raw JPEG byte buffers.

        Args:
            jpeg_list: List of JPEG-encoded image bytes (max 5).

        Returns:
            List of FrameResult, one per input image, in the same order.
        """
        assert self.ready, "Model not loaded — call load() first"

        # Decode JPEG bytes → PIL Images
        pil_images = []
        for i, raw in enumerate(jpeg_list):
            try:
                img = Image.open(io.BytesIO(raw)).convert("RGB")
                pil_images.append(img)
            except Exception as e:
                logger.warning(f"Image {i} decode failed: {e}")
                pil_images.append(None)

        # Run batch prediction (Ultralytics handles batching internally)
        valid_indices = [i for i, img in enumerate(pil_images) if img is not None]
        valid_images = [pil_images[i] for i in valid_indices]

        results_map: dict[int, any] = {}

        if valid_images:
            t0 = time.perf_counter()
            yolo_results = self.model.predict(
                source=valid_images,
                imgsz=IMGSZ,
                conf=CONF_THRESHOLD,
                iou=IOU_THRESHOLD,
                device=DEVICE,
                verbose=False,
                half=HALF,
            )
            elapsed_ms = (time.perf_counter() - t0) * 1000

            per_image_ms = elapsed_ms / len(valid_images)
            for idx, r in zip(valid_indices, yolo_results):
                results_map[idx] = (r, per_image_ms)

        # Build structured output
        frame_results = []
        for i in range(len(jpeg_list)):
            if i not in results_map:
                # Failed decode — return empty result
                frame_results.append(FrameResult(
                    image_index=i, image_w=0, image_h=0,
                    detections=[], annotated_b64="", inference_ms=0.0,
                ))
                continue

            r, ms = results_map[i]
            img = pil_images[i]
            img_w, img_h = img.size

            # Extract detections
            detections = []
            if r.boxes is not None and len(r.boxes) > 0:
                for b in r.boxes:
                    cid = int(b.cls.item())
                    conf = float(b.conf.item())
                    x1, y1, x2, y2 = b.xyxy[0].tolist()

                    # Normalized center-xywh (for vessel compute path evaluation)
                    cx = ((x1 + x2) / 2.0) / img_w
                    cy = ((y1 + y2) / 2.0) / img_h
                    nw = (x2 - x1) / img_w
                    nh = (y2 - y1) / img_h

                    detections.append(Detection(
                        class_id=cid,
                        class_name=self.class_names[cid],
                        confidence=round(conf, 4),
                        bbox_xyxy=[round(v, 1) for v in [x1, y1, x2, y2]],
                        bbox_xywh_norm=[round(v, 6) for v in [cx, cy, nw, nh]],
                    ))

            # Generate annotated image as base64 JPEG
            annotated_bgr = r.plot()                    # BGR numpy
            annotated_rgb = annotated_bgr[:, :, ::-1]   # → RGB
            annotated_pil = Image.fromarray(annotated_rgb)

            buf = io.BytesIO()
            annotated_pil.save(buf, format="JPEG", quality=ANNOTATED_JPEG_QUALITY)
            b64 = base64.b64encode(buf.getvalue()).decode("ascii")

            frame_results.append(FrameResult(
                image_index=i,
                image_w=img_w,
                image_h=img_h,
                detections=detections,
                annotated_b64=b64,
                inference_ms=round(ms, 1),
            ))

        return frame_results


# Module-level singleton
engine = InferenceEngine()
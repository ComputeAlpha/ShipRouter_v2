"""
Image Feeder
Sequential, round-robin iterator over a folder of JPEGs.

Used as the synthetic camera source for v2_lite. When a real camera is
available, replace this module (same `next_batch()` contract) without
touching cv_service.
"""

import logging
from pathlib import Path

from ..config import CV_IMAGE_DIR, CV_BATCH_SIZE

logger = logging.getLogger(__name__)


class ImageFeeder:
    """
    Walks a folder of JPEGs, yielding fixed-size batches, wrapping around
    at the end.
    """

    def __init__(self, image_dir: Path = CV_IMAGE_DIR, batch_size: int = CV_BATCH_SIZE):
        self._image_dir = Path(image_dir)
        self._batch_size = batch_size
        self._paths: list[Path] = []
        self._cursor = 0
        self._load()

    def _load(self) -> None:
        if not self._image_dir.is_dir():
            logger.error(f"Image dir does not exist: {self._image_dir}")
            self._paths = []
            return
        paths = sorted(self._image_dir.glob("*.jpg"))
        if not paths:
            paths = sorted(self._image_dir.glob("*.jpeg"))
        self._paths = paths
        logger.info(f"ImageFeeder loaded {len(paths)} images from {self._image_dir}")

    def next_batch(self) -> list[tuple[str, bytes]]:
        """
        Return the next batch_size images as (filename, jpeg_bytes).
        Wraps around the end of the list.
        """
        if not self._paths:
            return []
        batch: list[tuple[str, bytes]] = []
        for _ in range(self._batch_size):
            p = self._paths[self._cursor % len(self._paths)]
            self._cursor = (self._cursor + 1) % len(self._paths)
            try:
                batch.append((p.name, p.read_bytes()))
            except OSError as e:
                logger.warning(f"Failed to read {p}: {e}")
        return batch

    @property
    def count(self) -> int:
        return len(self._paths)

    @property
    def cursor(self) -> int:
        return self._cursor

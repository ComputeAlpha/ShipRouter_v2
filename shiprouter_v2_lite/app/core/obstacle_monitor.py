"""
Obstacle Monitor
Debounced alarm state machine for obstacles in the vessel path.

Mirrors FuelMonitor but operates on *batches* not seconds: each CV batch
either contains an in-path detection or it doesn't.  N consecutive dirty
batches trigger the alarm; M consecutive clean batches auto-clear it.

States:
  INACTIVE     — no in-path objects recently
  ACTIVE       — alarm on; captain sees banner, LoRa flag set
  AWAITING_ACK — object cleared; waiting for captain to acknowledge
"""

import logging
from dataclasses import dataclass
from datetime import datetime
from typing import Optional

from ..config import (
    ObstacleState,
    OBSTACLE_DEBOUNCE_BATCHES,
    OBSTACLE_CLEAR_BATCHES,
)

logger = logging.getLogger(__name__)


@dataclass
class ObstacleMonitorState:
    state: str
    consecutive_dirty: int
    consecutive_clean: int
    last_object_count: int
    triggered_at: Optional[datetime]

    def to_dict(self) -> dict:
        return {
            "state": self.state,
            "is_active": self.state == ObstacleState.ACTIVE,
            "awaiting_acknowledgment": self.state == ObstacleState.AWAITING_ACK,
            "consecutive_dirty": self.consecutive_dirty,
            "consecutive_clean": self.consecutive_clean,
            "last_object_count": self.last_object_count,
            "triggered_at": self.triggered_at.isoformat() if self.triggered_at else None,
        }


class ObstacleMonitor:
    def __init__(
        self,
        debounce_batches: int = OBSTACLE_DEBOUNCE_BATCHES,
        clear_batches: int = OBSTACLE_CLEAR_BATCHES,
    ):
        self._debounce = max(1, int(debounce_batches))
        self._clear = max(1, int(clear_batches))
        self._state = ObstacleState.INACTIVE
        self._dirty = 0
        self._clean = 0
        self._last_count = 0
        self._triggered_at: Optional[datetime] = None

    def update(self, in_path_count: int) -> ObstacleMonitorState:
        """Feed one batch's in-path count. Returns updated state."""
        now = datetime.now()
        self._last_count = in_path_count
        dirty_batch = in_path_count > 0

        if dirty_batch:
            self._dirty += 1
            self._clean = 0
        else:
            self._clean += 1
            self._dirty = 0

        if self._state == ObstacleState.INACTIVE:
            if self._dirty >= self._debounce:
                self._state = ObstacleState.ACTIVE
                self._triggered_at = now
                logger.warning(f"OBSTACLE ALARM — {in_path_count} object(s) in path")

        elif self._state == ObstacleState.ACTIVE:
            if self._clean >= self._clear:
                self._state = ObstacleState.AWAITING_ACK
                logger.info("Obstacle cleared — awaiting acknowledgment")

        elif self._state == ObstacleState.AWAITING_ACK:
            if self._dirty >= self._debounce:
                self._state = ObstacleState.ACTIVE
                self._triggered_at = now
                logger.warning("Obstacle re-appeared before ack")

        return self.get_state()

    def acknowledge(self) -> bool:
        if self._state == ObstacleState.AWAITING_ACK:
            self._state = ObstacleState.INACTIVE
            self._triggered_at = None
            logger.info("Obstacle alarm acknowledged")
            return True
        return False

    def force_clear(self) -> None:
        self._state = ObstacleState.INACTIVE
        self._dirty = 0
        self._clean = 0
        self._triggered_at = None

    def get_state(self) -> ObstacleMonitorState:
        return ObstacleMonitorState(
            state=self._state,
            consecutive_dirty=self._dirty,
            consecutive_clean=self._clean,
            last_object_count=self._last_count,
            triggered_at=self._triggered_at,
        )

    @property
    def is_active(self) -> bool:
        return self._state == ObstacleState.ACTIVE

    @property
    def is_alarming(self) -> bool:
        """True when we want UI banner + LoRa flag (active or awaiting ack)."""
        return self._state in (ObstacleState.ACTIVE, ObstacleState.AWAITING_ACK)

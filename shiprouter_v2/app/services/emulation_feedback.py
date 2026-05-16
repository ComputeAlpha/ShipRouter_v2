"""
Emulation Feedback Service
==========================
Closes the loop between the local planner (DWA) and the GPS-emulated vessel
firmware so the synthetic GPS track actually follows the planner.

WHY THIS EXISTS
---------------
The emulated firmware (HW_src/shiprouter_vessel_v2_GPSemul) fabricates a GPS
track. Out of the box it sails due north at a fixed speed — the camera feed
shows obstacles the vessel never steers around, so the local planner looks
inert on the bench.

This service feeds the DWA's advisory decision back to the emulator:

    DWA snapshot  ->  chosen yaw-rate omega (rad/s), chosen speed v (m/s)
         |
         v   (ALL math happens here, on the Jetson)
    integrate omega over dt  ->  absolute compass course (deg true)
    convert v                ->  speed over ground (knots)
         |
         v
    serial: {"cmd":"nav","course":<deg>,"speed":<kn>}
         |
         v
    emulator dead-reckons its synthetic GPS along that course/speed

REAL-GPS COMPATIBILITY
----------------------
The "nav" command is a new downstream verb. The real-GPS firmware's
processCommand() only acts on {"cmd":"tx",...} and silently drops everything
else, so a "nav" command sent to a real vessel is a harmless no-op. In a real
deployment set EMULATION_FEEDBACK_ENABLED = False so this service never starts.

INTEGRATOR
----------
The course is integrator state owned here. It is seeded once from the GPS
heading (which, once the emulator emits GPRMC, equals the last course we
commanded) and advanced by `degrees(omega) * dt` each tick. The per-command
course change is clamped so the synthetic track stays smooth.
"""

from __future__ import annotations

import asyncio
import logging
import math
from dataclasses import dataclass
from datetime import datetime
from typing import Callable, Optional

from ..config import (
    EMULATION_DEFAULT_COURSE_DEG,
    EMULATION_FEEDBACK_HZ,
    EMULATION_MAX_TURN_DEG_PER_CMD,
    EMULATION_MIN_SPEED_MS,
)

logger = logging.getLogger(__name__)

_MS_TO_KNOTS = 1.0 / 0.514444


# ─── State-provider contract ────────────────────────────────────────────────
# RouterService injects a callback returning this dict (or None when there is
# nothing to act on — no GPS, no plan):
#
#   {
#       "heading_deg":  float | None,   # current GPS course-over-ground
#       "has_plan":     bool,           # planner produced a real plan
#       "decision":     str,            # "follow" | "avoid" | "hold" | ...
#       "chosen_v":     float | None,   # DWA chosen speed (m/s)
#       "chosen_omega": float | None,   # DWA chosen yaw-rate (rad/s)
#   }


@dataclass
class FeedbackResult:
    ok: bool
    reason: str
    course_deg: float
    speed_kn: float
    decision: str
    timestamp: datetime


class EmulationFeedbackService:
    def __init__(
        self,
        serial_send_cmd: Callable[[dict], bool],
        state_provider: Callable[[], Optional[dict]],
        hz: float = EMULATION_FEEDBACK_HZ,
        max_turn_deg: float = EMULATION_MAX_TURN_DEG_PER_CMD,
        min_speed_ms: float = EMULATION_MIN_SPEED_MS,
        default_course_deg: float = EMULATION_DEFAULT_COURSE_DEG,
    ):
        self._send = serial_send_cmd
        self._provider = state_provider
        self._interval = 1.0 / max(0.1, hz)
        self._max_turn_deg = max_turn_deg
        self._min_speed_ms = min_speed_ms
        self._default_course = default_course_deg

        self._course_deg: Optional[float] = None   # integrator state
        self._running = False
        self._task: Optional[asyncio.Task] = None

        self._tick_count = 0
        self._sent_count = 0
        self._err_count = 0
        self._last_result: Optional[FeedbackResult] = None

    # ── lifecycle ──────────────────────────────────────────────────────

    def start(self, loop: Optional[asyncio.AbstractEventLoop] = None) -> None:
        if self._running:
            return
        self._running = True
        loop = loop or asyncio.get_event_loop()
        self._task = loop.create_task(self._run())
        logger.info(
            f"EmulationFeedbackService started at {1.0 / self._interval:.1f} Hz"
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
        logger.info("EmulationFeedbackService stopped")

    # ── inner loop ─────────────────────────────────────────────────────

    async def _run(self) -> None:
        while self._running:
            try:
                await self._tick()
            except Exception as e:
                logger.error(f"Emulation feedback tick failed: {e}")
            try:
                await asyncio.sleep(self._interval)
            except asyncio.CancelledError:
                break

    async def _tick(self) -> None:
        self._tick_count += 1
        snap = self._provider() or {}

        heading = snap.get("heading_deg")
        has_plan = bool(snap.get("has_plan"))
        decision = snap.get("decision") or "idle"
        chosen_v = snap.get("chosen_v")
        chosen_omega = snap.get("chosen_omega")

        # Seed the course integrator from the first known GPS heading.
        if self._course_deg is None and heading is not None:
            self._course_deg = float(heading) % 360.0

        # Nothing to steer toward yet — leave the emulator on its own default
        # course rather than fighting it with stale commands.
        if not has_plan or chosen_omega is None:
            self._last_result = FeedbackResult(
                ok=False, reason="no plan — emulator left on default course",
                course_deg=self._course_deg if self._course_deg is not None else self._default_course,
                speed_kn=0.0, decision=decision, timestamp=datetime.now(),
            )
            return

        if self._course_deg is None:
            self._course_deg = self._default_course % 360.0

        # ── omega (rad/s) → integrated compass course (deg) ──────────────
        # The DWA yaw-rate is advisory; integrate it across this tick's dt
        # and clamp the per-command change so the synthetic track is smooth.
        d_course = math.degrees(float(chosen_omega)) * self._interval
        d_course = max(-self._max_turn_deg, min(self._max_turn_deg, d_course))
        self._course_deg = (self._course_deg + d_course) % 360.0

        # ── chosen speed (m/s) → speed over ground (knots) ───────────────
        # Floor the speed so the synthetic vessel keeps creeping even when the
        # DWA slows hard to "hold"; otherwise the emulation freezes.
        v_ms = max(float(chosen_v or 0.0), self._min_speed_ms)
        speed_kn = v_ms * _MS_TO_KNOTS

        cmd = {
            "cmd": "nav",
            "course": round(self._course_deg, 1),
            "speed": round(speed_kn, 1),
        }
        ok = await asyncio.to_thread(self._send, cmd)
        if ok:
            self._sent_count += 1
            reason = "sent"
        else:
            self._err_count += 1
            reason = "serial send failed"

        self._last_result = FeedbackResult(
            ok=ok, reason=reason,
            course_deg=round(self._course_deg, 1),
            speed_kn=round(speed_kn, 1),
            decision=decision, timestamp=datetime.now(),
        )

    # ── accessors ──────────────────────────────────────────────────────

    def status(self) -> dict:
        return {
            "running": self._running,
            "hz": round(1.0 / self._interval, 1),
            "max_turn_deg_per_cmd": self._max_turn_deg,
            "min_speed_ms": self._min_speed_ms,
            "course_deg": (
                round(self._course_deg, 1) if self._course_deg is not None else None
            ),
            "tick_count": self._tick_count,
            "sent_count": self._sent_count,
            "err_count": self._err_count,
            "last": {
                "ok": self._last_result.ok,
                "reason": self._last_result.reason,
                "course_deg": self._last_result.course_deg,
                "speed_kn": self._last_result.speed_kn,
                "decision": self._last_result.decision,
                "timestamp": self._last_result.timestamp.isoformat(),
            } if self._last_result else None,
        }

"""
LoRa Telemetry Service
Sends a compact JSON telemetry beacon every LORA_TX_INTERVAL_SECONDS
through the Arduino's LoRa bridge.

Arduino firmware contract (HW_src/shiprouter_vessel_v2_GPSemul.ino):
  - Expects one JSON object per line: {"cmd":"tx","payload":{...}}
  - Forwards `payload` JSON substring verbatim over LoRa SoftwareSerial
  - Rejects with err="too large" if the payload substring exceeds 55 bytes
  - Acks with {"ack":"tx","len":N,"seq":N}

Payload shape (compact, operational-domain-safe):
  {"i":<vessel_id>,"a":<lat.3f>,"o":<lon.3f>,"s":<kn>,"h":<deg>,"f":<flags>}

Worst-case size at Indian-coast operational values (id<10000, lat<100,
lon<100): ~53 bytes.  Flags bitfield:
  bit0=gps_valid  bit1=fuel_low  bit2=fuel_emergency  bit3=obstacle_alarm
"""

import asyncio
import json
import logging
from dataclasses import dataclass
from datetime import datetime
from typing import Callable, Optional

from ..config import (
    LORA_TX_INTERVAL_SECONDS,
    LORA_MAX_PAYLOAD_BYTES,
    VESSEL_ID,
)

logger = logging.getLogger(__name__)


FLAG_GPS_VALID       = 1 << 0
FLAG_FUEL_LOW        = 1 << 1
FLAG_FUEL_EMERGENCY  = 1 << 2
FLAG_OBSTACLE_ALARM  = 1 << 3


@dataclass
class TelemetrySnapshot:
    """Minimal fields needed to build the beacon payload."""
    gps_valid: bool
    latitude: Optional[float]
    longitude: Optional[float]
    speed_knots: Optional[float]
    heading_deg: Optional[float]
    fuel_low: bool
    fuel_emergency: bool
    obstacle_alarm: bool


def build_payload(snapshot: TelemetrySnapshot, vessel_id: int = VESSEL_ID) -> dict:
    """
    Build the compact JSON object.  Fields:
      i=vessel id, a=lat(3dp), o=lon(3dp), s=speed(kn), h=heading(deg), f=flags
    """
    flags = 0
    if snapshot.gps_valid:      flags |= FLAG_GPS_VALID
    if snapshot.fuel_low:       flags |= FLAG_FUEL_LOW
    if snapshot.fuel_emergency: flags |= FLAG_FUEL_EMERGENCY
    if snapshot.obstacle_alarm: flags |= FLAG_OBSTACLE_ALARM

    lat = round(snapshot.latitude, 3) if snapshot.latitude is not None else 0.0
    lon = round(snapshot.longitude, 3) if snapshot.longitude is not None else 0.0
    spd = int(round(snapshot.speed_knots)) if snapshot.speed_knots is not None else 0
    hdg = int(round(snapshot.heading_deg)) % 360 if snapshot.heading_deg is not None else 0

    return {
        "i": int(vessel_id) & 0xFFFF,
        "a": lat,
        "o": lon,
        "s": max(0, min(99, spd)),
        "h": max(0, min(359, hdg)),
        "f": flags,
    }


def serialize_payload(payload: dict) -> str:
    """Compact JSON — no spaces, stable key order matching the Arduino's scan."""
    return json.dumps(payload, separators=(",", ":"))


@dataclass
class LoRaTxResult:
    ok: bool
    reason: str
    payload_bytes: int
    payload_preview: str
    timestamp: datetime


class LoRaTelemetryService:
    """
    Runs a background asyncio task that pulls a telemetry snapshot from a
    provider callback every interval and asks the SerialInterface to TX it.
    """

    def __init__(
        self,
        serial_send_cmd: Callable[[dict], bool],
        snapshot_provider: Callable[[], TelemetrySnapshot],
        interval: float = LORA_TX_INTERVAL_SECONDS,
        vessel_id: int = VESSEL_ID,
        max_payload_bytes: int = LORA_MAX_PAYLOAD_BYTES,
    ):
        self._send = serial_send_cmd
        self._snapshot_provider = snapshot_provider
        self._interval = interval
        self._vessel_id = vessel_id
        self._max_bytes = max_payload_bytes
        self._task: Optional[asyncio.Task] = None
        self._running = False
        self._last_result: Optional[LoRaTxResult] = None
        self._tx_count = 0
        self._err_count = 0

    def start(self, loop: Optional[asyncio.AbstractEventLoop] = None) -> None:
        if self._running:
            return
        self._running = True
        loop = loop or asyncio.get_event_loop()
        self._task = loop.create_task(self._run())
        logger.info(f"LoRa telemetry started (every {self._interval}s)")

    async def stop(self) -> None:
        self._running = False
        if self._task is not None:
            self._task.cancel()
            try:
                await self._task
            except asyncio.CancelledError:
                pass
            self._task = None
        logger.info("LoRa telemetry stopped")

    async def _run(self) -> None:
        while self._running:
            try:
                await self.tx_once()
            except Exception as e:
                logger.error(f"LoRa tx loop error: {e}")
            try:
                await asyncio.sleep(self._interval)
            except asyncio.CancelledError:
                break

    async def tx_once(self) -> LoRaTxResult:
        """Build + send one beacon now. Stores last result."""
        snap = self._snapshot_provider()
        payload = build_payload(snap, self._vessel_id)
        serialized = serialize_payload(payload)
        size = len(serialized.encode("utf-8"))

        if size > self._max_bytes:
            self._err_count += 1
            result = LoRaTxResult(
                ok=False,
                reason=f"payload {size}B > {self._max_bytes}B limit",
                payload_bytes=size,
                payload_preview=serialized,
                timestamp=datetime.now(),
            )
            logger.warning(f"LoRa payload too large: {size}B — {serialized}")
            self._last_result = result
            return result

        cmd = {"cmd": "tx", "payload": payload}
        ok = await asyncio.to_thread(self._send, cmd)
        if ok:
            self._tx_count += 1
            reason = "sent"
        else:
            self._err_count += 1
            reason = "serial send failed"

        result = LoRaTxResult(
            ok=ok,
            reason=reason,
            payload_bytes=size,
            payload_preview=serialized,
            timestamp=datetime.now(),
        )
        self._last_result = result
        return result

    def status(self) -> dict:
        return {
            "running": self._running,
            "interval_s": self._interval,
            "vessel_id": self._vessel_id,
            "tx_count": self._tx_count,
            "err_count": self._err_count,
            "last": {
                "ok": self._last_result.ok,
                "reason": self._last_result.reason,
                "payload_bytes": self._last_result.payload_bytes,
                "payload_preview": self._last_result.payload_preview,
                "timestamp": self._last_result.timestamp.isoformat(),
            } if self._last_result else None,
        }

# ShipRouter_v2

**ShipRouter_v2** is an integrated marine navigation and vessel-safety platform. It combines an embedded microcontroller for sensor acquisition, an edge compute node for orchestration and routing, and a marine object-detection AI pipeline. The system provides live GPS tracking, fuel-level monitoring with emergency auto-routing, A\*-based sea-path planning around land masses, LoRa telemetry back to a shore base station, and computer-vision obstacle warnings rendered on a browser-based map UI.

---

## 🚀 Latest Achievement — Fully On-Device Edge Inference (v2)

The headline milestone of this release is **`shiprouter_v2/`**: a self-contained edge build that runs the entire stack — including marine object detection — **locally on an NVIDIA Jetson Orin Nano**, with **no remote GPU server in the loop**.

| | v1 (legacy) | v2-lite | **v2 (latest)** |
|---|---|---|---|
| Edge host | Raspberry Pi | Raspberry Pi 5 | **Jetson Orin Nano 8GB** |
| Object detection | Remote GPU | Remote GPU (`wss://…/ws/infer`) | **On-device TensorRT** |
| Inference engine | Ultralytics PyTorch (cloud) | Ultralytics PyTorch (cloud) | **YOLOv11m → TensorRT FP16 engine** |
| Network dependency | Required | Required | **None — runs fully offline** |
| Local planner | Single-tier | Single-tier | **Two-tier: global A\* + reactive DWA** |
| Emulation | Fixed-track GPS | Fixed-track GPS | **Closed-loop steered emulation** |

What's new in v2:

- **On-device TensorRT inference** — the YOLOv11m marine detector is exported and compiled into a Jetson-native FP16 TensorRT engine (batch 5, 1280 px). The WebSocket AI server is gone; detections happen on the same board that runs routing, so the system works with **zero connectivity**.
- **Two-tier planner** — a global **A\* sea router** plots the harbor-to-harbor path, while a reactive **Dynamic Window Approach (DWA)** local planner advises real-time obstacle-avoidance manoeuvres (advisory `follow` / `avoid` / `hold` output).
- **Closed-loop steered emulation** — the Jetson integrates the DWA's yaw-rate advisory into an absolute compass course and feeds it back to the GPS-emulated firmware, so the synthetic vessel actually tracks the planner instead of sailing a fixed heading. Real-GPS firmware is unaffected (compatible by verb-drop).
- **Shore base station** — LoRa telemetry is received by a dedicated **Arduino Nano ESP32** base-station node (see circuit below).

> Full v2 implementation details — TensorRT build pipeline, navigation algorithms, configuration, API — are documented in **[`shiprouter_v2/README.md`](./shiprouter_v2/README.md)**.

---

## Architecture

```
┌──────────────────────────────┐
│ Vessel MCU (HW_src)          │   NavIC/GNSS, Fuel Sensor, LoRa E32
│  Arduino Nano R4             │
│  5 Hz JSON telemetry         │◀──── {"cmd":"nav"} closed-loop steering
└────────────┬─────────────────┘                       ▲
             │ USB Serial (115200)                      │
             ▼                                          │
┌────────────────────────────────────────────┐          │
│ Edge Node                                  │──────────┘
│  • v2:      Jetson Orin Nano  (on-device)   │
│  • v2-lite: Raspberry Pi 5    (remote GPU)  │
│                                             │
│  FastAPI + Uvicorn · A* sea routing ·       │
│  DWA local planner · TensorRT inference ·   │
│  Leaflet.js map UI                          │
└────────────┬───────────────────────────┬────┘
             │ HTTP + WebSocket (~2 Hz)   │ LoRa 900 MHz
             ▼                            ▼
       Web browser UI            ┌──────────────────────┐
       (Leaflet.js)              │ Shore Base Station   │
                                 │ Arduino Nano ESP32   │
                                 │ + E32 LoRa Rx        │
                                 └──────────────────────┘
```

In **v2** the GPU inference server is removed entirely — detection runs on the Jetson. In **v2-lite** the edge node still offloads inference to a remote `shiprouter_ai` GPU server over WebSocket.

---

## Hardware

### Vessel Embedded System

The vessel node is an **Arduino Nano R4** (Renesas RA4M1) that acquires GPS and fuel data and drives the LoRa uplink. A BeiTian NavIC/GNSS module supplies position, a DFRobot non-contact capacitive sensor reports fuel presence, and an EBYTE E32 900T30D radio handles the 900 MHz telemetry link. A 200 µF capacitor stabilises the supply rail during LoRa transmit bursts.

![ShipRouter Vessel Embedded System wiring diagram](./docs/images/VesselEmbedded.png)

| Pin | Function |
|-----|----------|
| D0 / D1 | NavIC / GNSS module (`Serial1`, NMEA) |
| D6 / D7 | LoRa E32 TX / RX (`SoftwareSerial`) |
| D8 | Fuel sensor signal |
| D9 | Fuel sensor mode (pulled LOW) |

### Shore Base Station

The base station is an **Arduino Nano ESP32** paired with an E32 900T30D radio configured as a LoRa receiver. It picks up the compact status packets transmitted by the vessel and — using the ESP32's onboard Wi-Fi — relays them shoreside. A 100 µF capacitor provides the same transmit-burst rail stability as the vessel node.

![ShipRouter Base Station wiring diagram](./docs/images/BaseStation.png)

---

## Repository Layout

| Path | Role | Runtime |
|------|------|---------|
| `HW_src/` | Arduino firmware — vessel MCU (GPS + fuel + LoRa), GPS-emulation variant, and base-station LoRa Rx | Arduino IDE, C/C++ |
| `shiprouter_v2/` | **Latest — Jetson Orin Nano edge app** with on-device TensorRT inference and two-tier planner | Python 3.10, FastAPI, TensorRT |
| `shiprouter_v2_lite/` | Raspberry Pi 5 edge app: orchestration, routing, REST/WebSocket API, web UI (remote GPU) | Python 3.10+, FastAPI |
| `shiprouter_ai/` | GPU inference service: YOLOv11m marine object detection (used by v2-lite only) | Python 3, FastAPI, CUDA |
| `docs/images/` | Hardware circuit diagrams | — |
| `LICENSE` | MIT License | — |

---

## Tech Stack

**Embedded (HW_src)**
- Vessel: Arduino Nano R4 (Renesas RA4M1, 3.3 V logic)
- Base station: Arduino Nano ESP32 (Wi-Fi)
- NavIC / GNSS module on `Serial1` (NMEA, 115200 baud)
- DFRobot capacitive liquid-level sensor (fuel) on D8/D9
- E32-900T30D LoRa radio on `SoftwareSerial` (D6/D7, 9600 baud, transparent mode)
- On-board RGB LED for operator status (GREEN / YELLOW / RED / PURPLE / CYAN)

**Edge — v2 (Jetson Orin Nano)**
- JetPack 6.2 (L4T R36.5), CUDA 12.6, TensorRT 10.3, Python 3.10
- YOLOv11m compiled to a native FP16 TensorRT engine (batch 5, 1280 px)
- Two-tier planner: A\* sea routing + Dynamic Window Approach local planner
- FastAPI, Uvicorn, `pyserial`, `pynmea2`, `shapely`, Leaflet.js UI

**Edge — v2-lite (Raspberry Pi 5)**
- FastAPI, Uvicorn, `websockets`
- `pyserial`, `pynmea2`, `shapely`, `pyproj`, `fiona`
- Custom A\* route engine over a pre-computed navigation grid
- Offloads inference to `shiprouter_ai` over a `msgpack` WebSocket

**AI (shiprouter_ai — v2-lite only)**
- Ultralytics YOLOv11m, custom-trained marine weights
- FastAPI WebSocket endpoint, `msgpack` protocol, FP16 inference on CUDA
- Max batch size: 5 images at 1280 px input

---

## Getting Started

Pick the build that matches your edge hardware:

### v2 — Jetson Orin Nano (recommended, fully offline)

See **[`shiprouter_v2/README.md`](./shiprouter_v2/README.md)** for the complete guide: TensorRT engine build, installation on JetPack, configuration, running, and API reference.

```bash
cd shiprouter_v2
pip install -r requirements.txt
python tools/build_trt_engine.py        # one-time: builds the TensorRT engine
uvicorn app.main:app --host 0.0.0.0 --port 8000
```

### v2-lite — Raspberry Pi 5 (remote GPU)

See **[`shiprouter_v2_lite/README.md`](./shiprouter_v2_lite/README.md)** for full details.

```bash
cd shiprouter_v2_lite
pip install -r requirements.txt --break-system-packages
uvicorn app.main:app --host 0.0.0.0 --port 8000
```

Optionally host your own inference server from `shiprouter_ai/` (otherwise v2-lite uses the default hosted endpoint).

### Flash the Firmware (`HW_src/`)

1. Open `HW_src/shiprouter_vessel_v2/shiprouter_vessel_v2.ino` (or the `…_GPSemul/` variant for bench testing) in Arduino IDE.
2. Board: **Arduino Nano R4**. Select the correct serial port.
3. **Disconnect D0 / D1** (GPS TX/RX) before uploading — they share the hardware UART used for flashing.
4. Upload, then reconnect D0 / D1.
5. For the shore receiver, flash `HW_src/experiments/base_lora_rx/base_lora_rx.ino` to the **Arduino Nano ESP32** base station.

> The GPS-emulation firmware (`shiprouter_vessel_v2_GPSemul/`) is steered closed-loop by v2 — it dead-reckons synthetic GPS along the course/speed commanded by the Jetson. Reflash it whenever the emulation feedback protocol changes.

Open `http://<edge-ip>:8000` in a browser. The UI shows the live position, nearest harbors, fuel state, active route, the DWA local-planner advisory, and AI obstacle warnings.

---

## Runtime Workflow

1. **Vessel MCU** samples GPS + fuel and streams JSON telemetry to the edge node at 5 Hz: `{"fuel": 1, "nmea": "$GPGGA,..."}`.
2. **RouterService** parses NMEA, updates navigation state, runs the fuel state machine, and keeps the top-N nearest harbors sorted by great-circle distance.
3. When a harbor is selected (manually or by an automatic low-fuel trigger), the **A\* sea router** builds a composite route around land masses to the destination harbor.
4. The **DWA local planner** continuously evaluates the camera-derived obstacle field and advises a real-time manoeuvre (`follow` / `avoid` / `hold`).
5. **Computer vision** batches JPEG frames and detects marine obstacles — on-device via TensorRT in **v2**, or over a WebSocket to `shiprouter_ai` in **v2-lite**.
6. **LoRa telemetry** serializes a compact status packet (vessel ID, lat/lon, fuel, mode) and the vessel MCU transmits it on the E32 to the **shore base station**.
7. The **browser UI** receives a ~2 Hz WebSocket push and renders position, fuel gauge, mode indicator, route polyline, planner advisory, and annotated AI frames on a Leaflet map.

Emergency mode engages automatically after `FUEL_DEBOUNCE_SECONDS` of continuous low-fuel readings; the router immediately plots a course to the nearest harbor.

---

## License

MIT — see [`LICENSE`](./LICENSE).

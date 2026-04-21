# ShipRouter_v2

**ShipRouter_v2** is an integrated marine navigation and vessel-safety platform. It combines an embedded microcontroller (Arduino Nano R4) for sensor acquisition, a Raspberry Pi 5 edge node for orchestration and routing, and a GPU-backed AI inference service for marine object detection. The system provides live GPS tracking, fuel-level monitoring with emergency auto-routing, A\*-based sea-path planning around land masses, LoRa telemetry back to shore, and computer-vision obstacle warnings rendered on a browser-based map UI.

---

## Architecture

```
┌──────────────────────────────┐
│ Arduino Nano R4 (HW_src)     │   NavIC/GNSS, Fuel Sensor, LoRa E32
│  5 Hz JSON telemetry         │
└────────────┬─────────────────┘
             │ USB Serial (115200)
             ▼
┌──────────────────────────────┐        WebSocket (msgpack)         ┌─────────────────────────┐
│ Raspberry Pi 5               │  ───── JPEG batches (5 frames) ──▶ │ GPU Inference Server    │
│ shiprouter_v2_lite           │                                    │ shiprouter_ai           │
│ FastAPI + Uvicorn, Shapely,  │  ◀──── Detections + annotated ──── │ YOLOv11m (Ultralytics)  │
│ A* routing, Leaflet UI       │                                    │ wss://shipai.../ws/infer│
└────────────┬─────────────────┘                                    └─────────────────────────┘
             │ HTTP + WebSocket (~2 Hz)
             ▼
       Web browser UI (Leaflet.js)
```

The three components live in the directories shown in parentheses and can be developed independently.

---

## Repository Layout

| Path | Role | Runtime |
|------|------|---------|
| `HW_src/` | Arduino firmware for the vessel MCU (GPS + fuel + LoRa) | Arduino IDE, C/C++ |
| `shiprouter_v2_lite/` | Raspberry Pi edge app: orchestration, routing, REST/WebSocket API, web UI | Python 3.10+, FastAPI |
| `shiprouter_ai/` | GPU inference service: YOLOv11m marine object detection | Python 3, FastAPI, CUDA |
| `LICENSE` | MIT License | — |

---

## Tech Stack

**Embedded (HW_src)**
- Arduino Nano R4 (Renesas RA4M1, 3.3 V logic)
- NavIC / GNSS module on `Serial1` (NMEA, 115200 baud)
- DFRobot capacitive liquid-level sensor (fuel) on D8/D9
- E32-900T30D LoRa radio on `SoftwareSerial` (D6/D7, 9600 baud, transparent mode)
- On-board RGB LED for operator status (GREEN / YELLOW / RED / PURPLE / CYAN)

**Edge (shiprouter_v2_lite)**
- FastAPI, Uvicorn, `websockets`
- `pyserial`, `pynmea2` for Arduino communication and GPS parsing
- `shapely`, `pyproj`, `fiona` for land/sea classification against Natural Earth coastline data
- Custom A\* route engine over a pre-computed navigation grid (`dataset/geodata/navigation_grid.json`)
- Leaflet.js frontend served from `app/static/`

**AI (shiprouter_ai)**
- Ultralytics YOLOv11m with a custom-trained marine weights file (`yolo11m_lars_phase1.pt`)
- FastAPI WebSocket endpoint, `msgpack` binary protocol, FP16 (half-precision) inference on CUDA
- Max batch size: 5 images at 1280 px input

---

## Getting Started

### Prerequisites

- Raspberry Pi 5 (or any Linux host) with Python 3.10+
- Arduino IDE 2.x, Arduino Nano R4 board package
- A CUDA-capable GPU host for the AI service (or point `AI_WS_URL` at the hosted endpoint — see below)
- USB cable (Pi ⇄ Arduino)

### 1. Flash the Firmware (`HW_src/`)

1. Open `HW_src/shiprouter_vessel_v2/shiprouter_vessel_v2.ino` in Arduino IDE.
2. Board: **Arduino Nano R4**. Select the correct serial port.
3. **Disconnect D0 / D1** (GPS TX/RX) before uploading — they share the hardware UART used for flashing.
4. Upload, then reconnect D0 / D1.

Firmware wiring summary:

| Pin | Function |
|-----|----------|
| D0 / D1 | NavIC / GNSS module (`Serial1`) |
| D6 / D7 | LoRa E32 TX / RX |
| D8 | Fuel sensor signal |
| D9 | Fuel sensor mode (pulled LOW) |

A GPS-emulation variant (`shiprouter_vessel_v2_GPSemul/`) is available for bench testing without a real fix.

### 2. Run the Edge Service (`shiprouter_v2_lite/`)

```bash
cd shiprouter_v2_lite
pip install -r requirements.txt --break-system-packages
uvicorn app.main:app --host 0.0.0.0 --port 8000
```

Open `http://<pi-ip>:8000` in a browser. The UI shows the live position, nearest harbors, fuel state, active route, and AI obstacle warnings.

Key settings live in `shiprouter_v2_lite/app/config.py`:

| Setting | Default | Purpose |
|---------|---------|---------|
| `SERIAL_PORT` | `/dev/ttyACM0` | Arduino serial device |
| `SERIAL_BAUDRATE` | `115200` | Must match firmware |
| `FUEL_DEBOUNCE_SECONDS` | `2.0` | Low-fuel trigger debounce |
| `TOP_N_HARBORS` | `3` | Nearest harbors shown in UI |
| `AI_WS_URL` | `wss://shipai.saarcit360.in/ws/infer` | Remote inference endpoint |
| `CV_BATCH_SIZE` / `CV_BATCH_INTERVAL_SECONDS` | `5` / `5.0` | CV throughput |
| `LORA_TX_INTERVAL_SECONDS` | `10.0` | Uplink cadence to shore |
| `LORA_MAX_PAYLOAD_BYTES` | `55` | E32 transparent-mode limit |

Harbors are defined in `dataset/harbors.csv` (`name,latitude,longitude,description`). Coastline data (`ne_10m_land.shp` and friends) must be placed under `dataset/geodata/`. The navigation grid can be regenerated with `python tools/generate_grid.py --resolution 10`.

### 3. (Optional) Run the AI Service (`shiprouter_ai/`)

Only needed if you are hosting your own inference server; otherwise the Pi will talk to the default hosted endpoint.

```bash
cd shiprouter_ai/service
python -m venv ../venv && source ../venv/bin/activate
pip install -r requirements.txt
uvicorn main:app --host 0.0.0.0 --port 8888
```

Put the trained weights at the path declared in `shiprouter_ai/service/config.py` (`WEIGHTS_PATH`). Endpoints:

- `GET /health` — model status and class list
- `WS /ws/infer` — send a msgpack-encoded list of JPEG bytes, receive JSON with detections and base64 annotated frames

Use `shiprouter_ai/service/test_client.py` to smoke-test the pipeline with sample images in `test_images/scr_valid/`.

---

## Runtime Workflow

1. **Arduino** samples GPS + fuel and streams JSON telemetry to the Pi at 5 Hz:
   `{"fuel": 1, "nmea": "$GPGGA,..."}`.
2. **RouterService** on the Pi parses NMEA, updates the navigation state, runs the fuel state machine, and keeps the top-N nearest harbors sorted by great-circle distance.
3. When a harbor is selected (via the UI or an automatic low-fuel trigger), **SeaRouter** builds a composite route: a straight leg from the current position to the nearest sea node, an A\* path across the sea-grid to the harbor's nearest sea node, then a final leg into harbor.
4. **CVService** batches JPEG frames (5 at a time, every 5 s) and sends them to the AI service over WebSocket. Detections above confidence threshold raise obstacle warnings surfaced on the map.
5. **LoRaTelemetryService** serializes a compact status packet (vessel ID, lat/lon, fuel, mode) and instructs the Arduino to transmit it on the E32 at `LORA_TX_INTERVAL_SECONDS`.
6. The **browser UI** receives a ~2 Hz WebSocket push and renders position, fuel gauge, mode indicator, active route polyline, and annotated AI frames on a Leaflet map.

Emergency mode is engaged automatically when `FUEL_DEBOUNCE_SECONDS` of continuous low-fuel readings are observed; the router immediately plots a course to the nearest harbor.

---

## License

MIT — see [`LICENSE`](./LICENSE).

# ShipRouter v2 (non-lite) — Jetson Orin Nano Edge Build

ShipRouter v2 is the **full edge build** of the ShipRouter marine navigation
and vessel-safety platform. It runs entirely on an **NVIDIA Jetson Orin Nano**:
GPS tracking, fuel-emergency routing, A\*-based sea-path planning, **local
TensorRT object detection**, a **reactive local planner**, LoRa telemetry, and
a browser map UI — with **no dependency on a remote GPU server**.

It is a direct evolution of `shiprouter_v2_lite/` (the Raspberry Pi build): the
orchestration, routing and UI are ported across, but two things change
fundamentally — **inference moves on-device** and the **single-tier route
planner becomes two-tier** (a global A\* planner plus a reactive local DWA
planner that steers around camera-detected obstacles).

---

## Table of Contents

- [What's New in v2](#whats-new-in-v2)
- [System Architecture](#system-architecture)
- [On-Device Inference Pipeline (TensorRT)](#on-device-inference-pipeline-tensorrt)
- [Navigation Algorithms](#navigation-algorithms)
  - [Tier 1 — Global Planner (A\* Sea Routing)](#tier-1--global-planner-a-sea-routing)
  - [Tier 2 — Local Planner (Dynamic Window Approach)](#tier-2--local-planner-dynamic-window-approach)
  - [Obstacle Projection — the inverse corridor model](#obstacle-projection--the-inverse-corridor-model)
  - [Monotonic waypoint progress](#monotonic-waypoint-progress)
  - [Fuel Monitoring & Emergency Mode](#fuel-monitoring--emergency-mode)
- [Emulation Feedback Loop](#emulation-feedback-loop)
- [Services & Runtime Data Flow](#services--runtime-data-flow)
- [Directory Layout](#directory-layout)
- [Installation & Setup](#installation--setup)
- [Running](#running)
- [Configuration Reference](#configuration-reference)
- [API Reference](#api-reference)
- [Firmware](#firmware)
- [Troubleshooting](#troubleshooting)
- [License](#license)

---

## What's New in v2

The platform has gone through three generations:

| Generation | Compute host | AI inference | Route planning | Telemetry |
|------------|--------------|--------------|----------------|-----------|
| **v1** (legacy) | Raspberry Pi | — none — | Harbor distance/bearing, emergency redirect | — none — |
| **v2-lite** | Raspberry Pi 5 | **Remote** GPU server over WebSocket (`shiprouter_ai`) | **Single-tier**: global A\* sea routing | LoRa uplink |
| **v2 (this build)** | **Jetson Orin Nano 8 GB** | **Local** TensorRT, on-device | **Two-tier**: global A\* + reactive local DWA | LoRa uplink + steerable emulation |

### v2 vs v1

v1 was the original embedded + Raspberry Pi system: an Arduino streamed GPS and
fuel status, and the Pi showed live position, nearest harbors, and a
great-circle distance/bearing to a selected harbor, with an automatic
low-fuel emergency redirect. It had **no land/sea awareness, no path planning
around landmasses, no computer vision, and no LoRa**. v2 keeps the same safety
philosophy (advisory, operator-in-the-loop) but adds every layer above it.

### v2 vs v2-lite — the two headline changes

**1. Inference moved on-device.** v2-lite encoded JPEG batches and shipped them
over a `wss://` WebSocket to a separate CUDA server (`shiprouter_ai`) running
Ultralytics YOLOv11m. v2 replaces that network hop with a **TensorRT engine
executed locally on the Jetson's GPU**. The service contract is unchanged —
`trt_inference.TRTInferenceEngine.infer(jpegs)` mirrors the old
`AIInferenceClient` — so the rest of the app did not have to change. The
benefits: no network latency, no remote dependency, works fully offline at sea.

**2. The planner became two-tier.** v2-lite had one planner — the global A\*
sea router. It produced a fixed waypoint list and never reacted to what the
camera saw; CV detections only raised an *alarm*. v2 adds a second tier: a
**Dynamic Window Approach (DWA) local planner** that runs at 5 Hz, consumes the
camera's obstacle estimates, and produces an advisory short-horizon trajectory
that bends the route around obstacles the global planner cannot see (other
vessels, swimmers, debris, buoys).

Other additions in v2:

- **Obstacle world-pose estimation** (`obstacle_projection.py`) — inverts the
  camera corridor model so a 2-D detection box becomes a position in the
  vessel's local frame, and then in earth (lat/lon) coordinates.
- **Steerable GPS emulation feedback** — closes the loop so the synthetic-GPS
  bench firmware actually follows the planner (see
  [Emulation Feedback Loop](#emulation-feedback-loop)).
- **Tooling** — `tools/build_trt_engine.py` and `tools/test_trt_engine.py` for
  building and benchmarking the engine on-device.

---

## System Architecture

```
┌────────────────────────────────┐
│ Arduino Nano R4 (HW_src/)      │  GNSS / NMEA · Fuel sensor · LoRa E32
│  5 Hz JSON upstream            │  {"fuel":1,"nmea":"$GPGGA,..."}
└───────────────┬────────────────┘
                │ USB Serial 115200       ▲  downstream commands
                ▼                         │  {"cmd":"tx",...} {"cmd":"nav",...}
┌──────────────────────────────────────────────────────────────────────┐
│ Jetson Orin Nano 8 GB  —  shiprouter_v2/  (FastAPI + Uvicorn)         │
│                                                                       │
│  RouterService ── orchestrator, owns SystemState ─────────────────┐   │
│    ├─ SerialInterface   NMEA + fuel parsing, command TX           │   │
│    ├─ SeaRouter         TIER 1: A* global sea route               │   │
│    ├─ CVService ─────── ImageFeeder ▶ TRTInferenceEngine (GPU)    │   │
│    │                    YOLOv11m FP16, batch 5 @ 1280 px          │   │
│    ├─ LocalPlannerService  TIER 2: DWA reactive planner @ 5 Hz    │   │
│    ├─ LoRaTelemetryService compact uplink beacon                  │   │
│    └─ EmulationFeedbackService  steers the synthetic-GPS firmware │   │
│                                                                   │   │
│  FastAPI: REST  /api/*    ·    WebSocket  /api/ws  (state push)   │◀──┘
└───────────────────────────────┬───────────────────────────────────────┘
                                │ HTTP + WebSocket
                                ▼
                     Browser UI — Leaflet.js map
            live track · route · DWA overlay · CV preview · radar
```

Everything inside the Jetson box runs in **one Python process**. The serial
reader is a background thread; the CV, local-planner, LoRa and emulation
loops are `asyncio` tasks started from the FastAPI lifespan.

---

## On-Device Inference Pipeline (TensorRT)

The detector is **YOLOv11m** (Ultralytics), custom-trained on a marine dataset
(`yolo11m_lars_phase1`). It has **7 classes**:

```
0 boat_ship   1 row_boat   2 paddle_board   3 buoy   4 swimmer   5 animal   6 other
```

### Building the engine

`.pt` weights are not run directly — they are compiled once into a TensorRT
engine by **`tools/build_trt_engine.py`**, a three-phase pipeline:

1. **ONNX export** — Ultralytics exports the `.pt` to ONNX at the target input
   size (1280 px) and batch (5).
2. **Free GPU memory** — the export's torch/CUDA context is torn down before
   the build, because the Orin Nano's 8 GB is shared between CPU and GPU and
   building the engine in-process alongside Ultralytics caused out-of-memory
   failures.
3. **`trtexec` subprocess** — the engine is built by invoking NVIDIA's
   `trtexec` as a subprocess with FP16 enabled. A raw `trtexec` engine has no
   class names (it would report `class0…class998`), so the builder **prepends
   an Ultralytics metadata header** — `[4-byte LE length][JSON metadata][raw
   engine]` — carrying the 7 class names and stride. The resulting `.engine`
   (~44 MB) is what the app loads.

> The class names currently live only in the `.pt`. **If the model is
> retrained or swapped, update the metadata list in `build_trt_engine.py`** so
> the engine header stays correct.

```bash
python tools/build_trt_engine.py \
    --weights ../shiprouter_ai/deploy/weights/yolo11m_lars_phase1.pt \
    --output  models/yolo11m_lars_phase1.engine \
    --imgsz 1280 --batch 5 --half
```

### Runtime inference

`app/services/trt_inference.py` wraps the engine in `TRTInferenceEngine`, which
exposes an `async infer(jpegs) -> dict`. It decodes the JPEG batch, runs the
GPU inference, applies confidence/NMS thresholds, draws annotated frames, and
returns detections + annotated JPEGs — the **same dict shape** the old remote
`AIInferenceClient` produced, so `CVService` is agnostic to where inference
happens.

### Performance

Measured on an Orin Nano 8 GB (JetPack 6.2, FP16, 1280×1280, batch 5, default
power mode):

| Metric | Value |
|--------|-------|
| Inference per image | ~50 ms |
| Inference per batch (5) | ~254 ms |
| Wall-clock per image (incl. JPEG encode/decode) | ~93 ms |
| Sustained throughput | ~10.7 images/s |

`tools/test_trt_engine.py` is a standalone benchmark that reproduces these
numbers. The CV loop is tuned well within this headroom — see
[Configuration Reference](#configuration-reference).

---

## Navigation Algorithms

ShipRouter v2 plans in **two tiers** that always coexist — the local tier never
replaces the global plan, it only nudges the vessel off it temporarily.

```
SeaRouter            ── slow, long-horizon ── A* over a sea grid, ~km scale
   │                                          replans only on pose/destination change
   └─▶ next waypoint ─┐
                      ▼
LocalPlannerService  ── fast, short-horizon ── DWA at 5 Hz, ~tens-of-metres scale
                                               reacts to camera obstacles
   └─▶ advisory (v, ω) + trajectory + decision {follow | avoid | hold}
```

### Tier 1 — Global Planner (A\* Sea Routing)

The global planner answers *"what is the route to the harbour, around land?"*.
It is built from four cooperating modules:

- **`geo_classifier.py`** — classifies any lat/lon as sea or land using Natural
  Earth coastline polygons (`dataset/geodata/`). This is how the system knows
  whether the vessel is on water, and whether a grid cell is navigable.
- **`navigation_grid.py`** — a pre-computed grid of sea nodes (default 10 km
  resolution) covering the operating region; land cells are excluded.
- **`route_engine.py`** — runs **A\*** over that grid, with a great-circle
  heuristic, to find the shortest navigable sea path between two nodes.
- **`sea_router.py`** — the orchestrator. Given the vessel position and a
  destination harbour it builds a **composite route**: a short leg from the
  current position to the nearest sea node, the A\* path across the grid, and a
  final leg into the harbour. If the vessel starts on land it first routes to
  the nearest **embarkation harbour**. The route is **cached** and only
  recomputed when the destination changes or the vessel crosses the land/sea
  boundary — A\* is too expensive to run every tick.

`SeaRouter.get_guidance()` turns a route into live guidance: which **waypoint
is next**, the bearing and distance to it, and how far remains. That next
waypoint is the goal handed to Tier 2.

### Tier 2 — Local Planner (Dynamic Window Approach)

The local planner answers *"given what the camera sees right now, how should I
steer in the next few seconds?"*. It runs at **`LOCAL_PLANNER_HZ` (5 Hz)** in
`LocalPlannerService`, and the DWA core lives in `core/local_planner.py`.

Each tick:

1. **Build the goal in the vessel frame.** The global planner's next waypoint
   is converted from lat/lon to the vessel's local frame (`+x` forward, `+y` to
   starboard) using the current GPS heading.
2. **Build the obstacle set.** The latest CV batch's detections are turned into
   local-frame points by the [obstacle projection](#obstacle-projection--the-inverse-corridor-model)
   model. Obstacles beyond `DWA_OBSTACLE_GATE_RANGE_M` (80 m) are ignored.
3. **Sample the dynamic window.** Using the vessel kinematic model
   (`core/vessel_model.py` — a unicycle model with speed/yaw-rate and
   acceleration limits), the planner samples a grid of feasible
   `(v, ω)` commands reachable within one horizon: `DWA_V_SAMPLES` (7) ×
   `DWA_OMEGA_SAMPLES` (21) ≈ 147 candidates.
4. **Roll out and score.** Each candidate is integrated forward over
   `DWA_HORIZON_S` (6 s) and scored on three normalised terms:
   - **heading** — alignment of the rollout endpoint with the goal direction
     (weight `DWA_W_HEADING` = 1.0),
   - **clearance** — closest approach to any obstacle, inflated by the vessel
     safety radius (weight `DWA_W_CLEARANCE` = 1.6),
   - **velocity** — preference for making way (weight `DWA_W_VELOCITY` = 0.4).
   Candidates whose rollout collides are made infeasible.
5. **Pick & label.** The best-scoring candidate gives the advisory `(v, ω)`.
   The result is labelled:
   - **`follow`** — the chosen heading is within 15° of the global heading
     (open water, on plan),
   - **`avoid`** — the planner is diverging from the global heading to clear an
     obstacle,
   - **`hold`** — every candidate collides, or the best option is to stop.

**The output is advisory only.** It is published to the UI (a recommended
heading, a short trajectory polyline, a decision badge) and — in the emulation
build — fed back to steer the synthetic GPS. It is **never** sent to a real
vessel's actuators; the operator stays in the loop.

### Obstacle Projection — the inverse corridor model

A detection from the camera is a 2-D box. The local planner needs a *position*.
`core/obstacle_projection.py` inverts the camera's **corridor model**:

- The corridor model is a pinhole-plus-horizon approximation — it knows the
  camera FOV, the horizon line in the image, and the physical distance
  represented at the bottom edge of the frame.
- Inverting it maps a detection's foot point (bottom-centre of the box) to a
  **range and bearing**, then to a point in the vessel frame
  (`+x` forward, `+y` starboard).
- `vessel_xy_to_latlon()` projects that local point to earth coordinates via a
  great-circle offset, so obstacles can be drawn on the Leaflet map.

Range estimates degrade beyond ~80 m (the detection foot approaches the horizon
asymptote), which is why the DWA gates obstacles at `DWA_OBSTACLE_GATE_RANGE_M`.
The corridor geometry (`CORRIDOR_*` config) is tunable live from the UI.

### Monotonic waypoint progress

Waypoint arrival is **monotonic**: once the vessel comes within
`WAYPOINT_ARRIVAL_RADIUS_KM` (0.5 km) of a waypoint, that waypoint is marked
*reached* and never becomes the target again. `SeaRouter` tracks the furthest
reached index and only advances it.

This matters because the local planner closes a control loop: selecting the
"next waypoint" purely by distance is non-monotonic — after passing waypoint
*N* and steering toward *N+1*, the vessel moves away from *N*, *N* re-qualifies
as ">500 m away", and is re-selected — so the vessel U-turns and oscillates
between two points. The monotonic index makes a passed waypoint stay passed.

### Fuel Monitoring & Emergency Mode

`core/fuel_monitor.py` runs a debounced state machine on the binary fuel
signal. A low-fuel reading must persist for `FUEL_DEBOUNCE_SECONDS` (2 s) before
the system enters **emergency mode**, which auto-selects the nearest harbour as
the destination and replans. Exiting emergency mode requires an explicit
operator acknowledgement (`POST /api/emergency/acknowledge`).

The camera path has its own alarm: `core/obstacle_monitor.py` raises an
obstacle alarm when an in-path detection persists for `OBSTACLE_DEBOUNCE_BATCHES`
batches and clears it after `OBSTACLE_CLEAR_BATCHES` clean batches.

---

## Emulation Feedback Loop

The bench firmware `HW_src/shiprouter_vessel_v2_GPSemul/` fabricates a GPS
track instead of needing a real fix. Originally it sailed a fixed northward
course — so the local planner had nothing to visibly act on. v2 adds
`EmulationFeedbackService` to **close the loop**:

```
DWA decision ── chosen yaw-rate ω, speed v
      │   (ALL planner math runs on the Jetson)
      ▼
integrate ω → absolute compass course   ·   v → speed over ground
      │
      ▼   serial: {"cmd":"nav","course":<deg>,"speed":<kn>}
emulator dead-reckons its synthetic GPS along that course
      │
      ▼   emits GPRMC  →  Jetson sees a real heading  →  loop closes
```

All translation (yaw-rate → course) happens on the Jetson; the firmware only
dead-reckons along the course/speed it is told. The `nav` command is a new
downstream verb — the **real-GPS firmware ignores it** (it only acts on `tx`),
so the same code is safe on a production vessel. Set
`EMULATION_FEEDBACK_ENABLED = False` for a real deployment.

---

## Services & Runtime Data Flow

| Service | Cadence | Role |
|---------|---------|------|
| `SerialInterface` (thread) | 5 Hz in | Parse `{"fuel","nmea"}`; expose `send_cmd` for downstream |
| `RouterService` | on serial packet | Orchestrator — owns `SystemState`, runs fuel state machine, calls `SeaRouter`, broadcasts to WebSocket subscribers |
| `CVService` | batch ~every 1 s | `ImageFeeder` ▶ `TRTInferenceEngine` ▶ detections + annotated frames; drives `ObstacleMonitor` |
| `LocalPlannerService` | 5 Hz | DWA — advisory `(v, ω)` + trajectory + decision |
| `LoRaTelemetryService` | every 10 s | Build a ≤55-byte beacon, TX it via the Arduino's LoRa bridge |
| `EmulationFeedbackService` | 2 Hz | Steer the synthetic-GPS firmware (emulation only) |

The browser receives a WebSocket state push and renders the track, the global
route, the DWA trajectory spliced into the route line, the CV preview, the
top-down planner radar, and the fuel/mode/obstacle indicators.

---

## Directory Layout

```
shiprouter_v2/
├── app/
│   ├── main.py                     FastAPI entry point + lifespan
│   ├── config.py                   ALL tunable parameters
│   ├── api/routes.py               REST + WebSocket endpoints
│   ├── interfaces/                 Hardware I/O
│   │   ├── serial_interface.py     Arduino JSON link, command TX
│   │   ├── gps_interface.py        NMEA (GGA/RMC/VTG/GLL) parsing
│   │   └── sensor_interface.py     Fuel status parsing
│   ├── core/                       Pure algorithms (no hardware)
│   │   ├── geo_classifier.py       Land/sea classification
│   │   ├── navigation_grid.py      Pre-computed sea grid
│   │   ├── route_engine.py         A* pathfinding
│   │   ├── sea_router.py           TIER 1 — global route orchestration
│   │   ├── local_planner.py        TIER 2 — DWA core
│   │   ├── vessel_model.py         Kinematic model + rollout
│   │   ├── obstacle_projection.py  Detection → world pose
│   │   ├── obstacle_detector.py    Corridor geometry + in-path test
│   │   ├── obstacle_monitor.py     Obstacle alarm state machine
│   │   ├── fuel_monitor.py         Fuel emergency state machine
│   │   ├── harbor_manager.py       Harbor DB + nearest search
│   │   └── navigation.py           Great-circle math
│   ├── services/                   Orchestration & async loops
│   │   ├── router_service.py       Orchestrator + SystemState
│   │   ├── cv_service.py           CV batch loop
│   │   ├── trt_inference.py        Local TensorRT engine wrapper
│   │   ├── image_feeder.py         Synthetic camera (test images)
│   │   ├── local_planner_service.py  DWA 5 Hz loop
│   │   ├── lora_telemetry.py       LoRa uplink loop
│   │   └── emulation_feedback.py   Synthetic-GPS steering loop
│   └── static/                     Leaflet.js UI (index.html, css, js)
├── tools/
│   ├── build_trt_engine.py         .pt → .engine
│   └── test_trt_engine.py          Inference benchmark
├── models/                         .pt / .onnx / .engine artifacts
├── test_images/                    Validation images for the synthetic camera
├── dataset/                        harbors.csv + geodata/ coastline
├── install.sh                      One-shot Jetson env bootstrap
└── requirements.txt
```

---

## Installation & Setup

**Target:** Jetson Orin Nano 8 GB, JetPack 6.2 (L4T R36.5), CUDA 12.6,
TensorRT 10.3, Python 3.10.

```bash
cd shiprouter_v2
./install.sh          # creates venv (--system-site-packages for TensorRT),
                      # installs the NVIDIA aarch64 torch wheel, torchvision
                      # built from source, ultralytics, FastAPI stack
source venv/bin/activate
```

`install.sh` handles the Jetson-specific dependency chain — `torch` and
`torchvision` must come from NVIDIA's aarch64/cu126 wheels (the generic PyPI
wheels are built for the wrong GPU architecture), `tensorrt` is inherited from
the system site-packages, and `numpy` is pinned `<2`.

Then build the engine once:

```bash
python tools/build_trt_engine.py \
    --weights ../shiprouter_ai/deploy/weights/yolo11m_lars_phase1.pt \
    --output  models/yolo11m_lars_phase1.engine \
    --imgsz 1280 --batch 5 --half
```

Coastline data (`ne_10m_land.*`) goes under `dataset/geodata/`; harbours are
defined in `dataset/harbors.csv`.

---

## Running

```bash
source venv/bin/activate
uvicorn app.main:app --host 0.0.0.0 --port 8000
```

`--host 0.0.0.0` exposes the UI on the network — open `http://<jetson-ip>:8000`
from any machine. Select a harbour from the dropdown to start routing.

For best inference performance, pin the Jetson to max clocks (resets on
reboot):

```bash
sudo nvpmodel -m 0 && sudo jetson_clocks
```

---

## Configuration Reference

All parameters live in **`app/config.py`**. Key groups:

| Setting | Default | Purpose |
|---------|---------|---------|
| `SERIAL_PORT` / `SERIAL_BAUDRATE` | `/dev/ttyACM0` / `115200` | Arduino link |
| `WAYPOINT_ARRIVAL_RADIUS_KM` | `0.5` | Monotonic waypoint-reached radius |
| `TRT_ENGINE_PATH` | `models/…engine` | TensorRT engine file |
| `TRT_IMGSZ` / `TRT_BATCH_SIZE` / `TRT_HALF` | `1280` / `5` / `True` | Must match the engine build |
| `TRT_CONF_THRESHOLD` / `TRT_IOU_THRESHOLD` | `0.25` / `0.5` | Detection / NMS thresholds |
| `CV_BATCH_SIZE` | `5` | Images per inference (locked to `TRT_BATCH_SIZE`) |
| `CV_BATCH_INTERVAL_SECONDS` | `0.5` | Sleep between batches — batch period ≈ tick + this ≈ 1 s |
| `CV_PREVIEW_FPS` | `5.0` | UI annotated-frame playback rate |
| `LOCAL_PLANNER_HZ` | `5.0` | DWA planning frequency |
| `DWA_HORIZON_S` / `DWA_DT_S` | `6.0` / `0.5` | Rollout horizon / integration step |
| `DWA_V_SAMPLES` / `DWA_OMEGA_SAMPLES` | `7` / `21` | Dynamic-window grid |
| `DWA_W_HEADING` / `_CLEARANCE` / `_VELOCITY` | `1.0` / `1.6` / `0.4` | Scoring weights |
| `DWA_OBSTACLE_GATE_RANGE_M` | `80.0` | Ignore obstacles beyond this range |
| `VESSEL_V_MAX_MS` / `VESSEL_OMEGA_MAX_RAD` | — | Kinematic limits — **override per hull** |
| `VESSEL_SAFETY_RADIUS_M` | `4.0` | Clearance inflation around obstacles |
| `EMULATION_FEEDBACK_ENABLED` | `True` | **Set `False` for a real-GPS deployment** |
| `EMULATION_FEEDBACK_HZ` | `2.0` | Synthetic-GPS steering rate |
| `LORA_TX_INTERVAL_SECONDS` / `LORA_MAX_PAYLOAD_BYTES` | `10.0` / `55` | Uplink cadence / E32 limit |
| `FUEL_DEBOUNCE_SECONDS` | `2.0` | Low-fuel → emergency debounce |

---

## API Reference

REST routes are under `/api`; the UI uses the WebSocket for live state.

| Method & Path | Purpose |
|---------------|---------|
| `GET /` | Serve the Leaflet UI |
| `GET /health` | Service / serial / harbour health |
| `GET /api/status` | Full `SystemState` snapshot |
| `GET /api/harbors` · `/harbors/distances` · `/harbors/nearest` | Harbour data |
| `POST /api/harbor/select` · `/harbor/clear` | Set / clear destination |
| `POST /api/emergency/acknowledge` | Exit emergency mode |
| `GET /api/navigation` · `/fuel` · `/connection` | State slices |
| `GET /api/sea-routing/status` · `/route` · `/terrain` | Global route + land/sea |
| `GET /api/cv/status` · `/cv/latest` | CV service status / latest batch |
| `GET /api/cv/params` · `POST /api/cv/params` | Read / tune corridor geometry |
| `POST /api/obstacle/acknowledge` | Acknowledge an obstacle alarm |
| `GET /api/planner/status` · `/planner/latest` | Local planner config / latest plan |
| `GET /api/lora/status` | LoRa telemetry counters |
| `GET /api/emulation/feedback` | Emulation steering status (`{"enabled":false}` on real GPS) |
| `WS /api/ws` | Live `SystemState` push to the UI |

---

## Firmware

The Jetson talks to an **Arduino Nano R4** over USB serial. Two firmware
variants live in `HW_src/`:

- **`shiprouter_vessel_v2/`** — production firmware. Real GNSS on `Serial1`,
  fuel sensor on D8/D9, LoRa E32 on D6/D7. Upstream: `{"fuel","nmea"}` at 5 Hz.
  Downstream: `{"cmd":"tx",...}` for LoRa transmission.
- **`shiprouter_vessel_v2_GPSemul/`** — bench firmware (v2.0.2-emul). Synthesises
  GPGGA + GPRMC instead of needing a sky fix, and accepts the
  `{"cmd":"nav","course","speed"}` steering command from
  `EmulationFeedbackService`. **Requires reflash** if you are upgrading from an
  earlier emulation build.

The `nav` verb is additive — the production firmware drops unknown verbs, so
the Jetson code is compatible with both boards.

---

## Troubleshooting

| Symptom | Likely cause / fix |
|---------|--------------------|
| `no kernel image available for execution` | Wrong torch wheel — must be NVIDIA's aarch64/cu126 build (`install.sh` handles this) |
| `libcusparseLt.so.0: cannot open shared object file` | `pip install nvidia-cusparselt-cu12` and symlink into the venv |
| Engine build OOM | Build via `trtexec` subprocess (the default) — never in-process alongside Ultralytics |
| Detections show `class0…class998` | Engine missing the metadata header — rebuild with `build_trt_engine.py` |
| Inference latency creeps past ~100 ms/img | Thermal throttling or power mode reset — re-run `nvpmodel -m 0 && jetson_clocks` |
| Vessel oscillates between two waypoints | Stale build — the monotonic waypoint fix must be present in `sea_router.py` |
| Serial not connecting | Check `SERIAL_PORT` (`/dev/ttyACM0`) and that the Arduino is flashed |

---

## License

MIT — see [`../LICENSE`](../LICENSE).

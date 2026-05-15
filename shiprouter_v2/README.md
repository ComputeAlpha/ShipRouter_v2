# ShipRouter v2 (non-lite)

Full Jetson Orin Nano edge build of ShipRouter. Same architecture as
`shiprouter_v2_lite/`, but the AI inference path runs **locally on the
Jetson via TensorRT** instead of over WebSocket to a remote GPU.

## Layout

```
shiprouter_v2/
├── tools/
│   ├── build_trt_engine.py   # .pt -> .engine (Ultralytics export)
│   └── test_trt_engine.py    # standalone inference benchmark
├── models/                   # holds .pt, .onnx, .engine artifacts
├── test_images/              # symlinked validation set
├── benchmarks/               # latency reports (json)
├── install.sh                # one-shot Jetson env bootstrap
└── requirements.txt
```

The application code (port of `shiprouter_v2_lite/app/`) will be added
in a later step, once local inference is validated.

## Quick start

```bash
cd shiprouter_v2
./install.sh                    # creates venv, installs torch + ultralytics
source venv/bin/activate

# 1. Convert weights
python tools/build_trt_engine.py \
    --weights ../shiprouter_ai/deploy/weights/yolo11m_lars_phase1.pt \
    --output models/yolo11m_lars_phase1.engine \
    --imgsz 1280 --batch 5 --half

# 2. Test locally
python tools/test_trt_engine.py \
    --engine models/yolo11m_lars_phase1.engine \
    --images-dir ../shiprouter_ai/deploy/scr_valid \
    --batch 5 --rounds 5 --save-dir benchmarks/results
```

## Target

Jetson Orin Nano 8GB, JetPack 6.2 (CUDA 12.6, TensorRT 10.3, Python 3.10).

# ShipRouter AI Service

WebSocket-based marine object detection inference service.

## Architecture

```
┌─────────────────────┐       WebSocket (msgpack)       ┌───────────────────────┐
│   Raspberry Pi 5    │ ──────────────────────────────── │   AI Server (A6000)   │
│   (Vessel Compute)  │   wss://shipai.saarcit360.in    │   YOLOv11m @ 1280     │
│                     │        /ws/infer                 │                       │
│   Sends 5 JPEGs     │ ◄──────────────────────────────  │   Returns detections  │
│                     │    JSON + base64 images          │                       │
└─────────────────────┘                                  └───────────────────────┘
```

## Protocol

**Client → Server:** msgpack-encoded list of JPEG byte arrays  
**Server → Client:** JSON with detections + base64 annotated images

```
Protocol:
    Client → Server:  msgpack bytes = [jpeg_bytes_1, jpeg_bytes_2, ..., jpeg_bytes_N]
    Server → Client:  JSON = {
        "batch_id": "<uuid>",
        "count": N,
        "total_ms": 123.4,
        "results": [
            {
                "image_index": 0,
                "image_w": 1920,
                "image_h": 1080,
                "inference_ms": 24.5,
                "detections": [
                    {
                        "class_id": 0,
                        "class_name": "boat_ship",
                        "confidence": 0.87,
                        "bbox_xyxy": [100.0, 200.0, 400.0, 500.0],
                        "bbox_xywh_norm": [0.130, 0.324, 0.156, 0.278]
                    }, ...
                ],
                "annotated_b64": "<base64 JPEG>"
            }, ...
        ]
    }
```

## Quick Start

### Server (AI workstation)

```bash
cd ~/shiprouter_ai/service
source ../venv/bin/activate
pip install -r requirements.txt
python main.py
```

### Test (local — on the AI server itself)

```bash
# Terminal 2 — same machine
python test_client.py --host localhost --port 8888 --scheme ws --rounds 2 --save-dir ./test_output
```

### Test (production — from Pi or any remote machine)

```bash
pip install -r client_requirements.txt
python test_client.py --images-dir ./val_images --rounds 1
# Connects to wss://shipai.saarcit360.in/ws/infer by default
```

## API

### WebSocket: `wss://shipai.saarcit360.in/ws/infer`

### HTTP: `https://shipai.saarcit360.in/health`

Returns model status, loaded classes, and WebSocket URL.

## Files

| File | Purpose |
|------|---------|
| `main.py` | FastAPI app + WebSocket endpoint |
| `inference.py` | Model loading + batch prediction |
| `config.py` | All tunables (paths, thresholds, port) |
| `test_client.py` | Test client (for local or Pi testing) |
| `requirements.txt` | Server Python deps |
| `client_requirements.txt` | Pi-side Python deps |
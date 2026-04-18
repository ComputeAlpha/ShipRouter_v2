#!/usr/bin/env python3
"""
ShipRouter AI Service — Test Client

Simulates the Raspberry Pi vessel compute sending batches of validation
images to the AI server via WebSocket. Displays results and optionally
saves annotated images.

Usage (from the AI server itself, for local testing):
    python test_client.py --host localhost --port 8888 --scheme ws

Usage (from the Pi or any remote machine — production):
    python test_client.py --images-dir ./val_images --rounds 1

Usage (send multiple batches and save annotated results):
    python test_client.py --rounds 3 --save-dir ./results

Options:
    --host          Server hostname (default: shipai.saarcit360.in)
    --port          Server port (omit for production, set for local testing)
    --scheme        ws or wss (default: wss for production)
    --images-dir    Directory of JPEG images to send (default: val set)
    --batch-size    Images per batch (default: 5)
    --save-dir      Save annotated images to this directory (optional)
    --rounds        Number of batches to send (default: 1)
    --conf          Only show detections above this confidence (display filter)
"""
from __future__ import annotations

import argparse
import asyncio
import base64
import json
import sys
import time
from pathlib import Path

import msgpack
import websockets


async def send_batch(
    ws_url: str,
    image_paths: list[Path],
    batch_size: int,
    save_dir: Path | None,
    rounds: int,
    conf_filter: float,
):
    """Connect to the AI server and send image batches."""

    # Read all images into memory
    all_images = []
    for p in image_paths:
        all_images.append((p.name, p.read_bytes()))
    print(f"Loaded {len(all_images)} images from disk")

    # Split into batches
    batches = []
    for i in range(0, len(all_images), batch_size):
        batches.append(all_images[i : i + batch_size])

    if rounds > len(batches):
        rounds = len(batches)

    print(f"Sending {rounds} batch(es) of up to {batch_size} images each")
    print(f"Connecting to {ws_url} ...")

    async with websockets.connect(
        ws_url,
        max_size=50 * 1024 * 1024,    # 50 MB
        ping_interval=30,
        ping_timeout=60,
    ) as ws:
        print(f"Connected!\n")

        for batch_idx in range(rounds):
            batch = batches[batch_idx]
            names = [name for name, _ in batch]
            jpegs = [data for _, data in batch]

            # Pack with msgpack
            payload = msgpack.packb(jpegs, use_bin_type=True)
            payload_kb = len(payload) / 1024

            print(f"─── Batch {batch_idx + 1}/{rounds} ({len(batch)} images, {payload_kb:.0f} KB) ───")
            for n in names:
                print(f"  → {n}")

            # Send and time the round-trip
            t0 = time.perf_counter()
            await ws.send(payload)
            response_raw = await ws.recv()
            rtt_ms = (time.perf_counter() - t0) * 1000

            # Parse response
            resp = json.loads(response_raw)

            if "error" in resp:
                print(f"  ✗ Server error: {resp['error']}")
                continue

            print(f"  Round-trip: {rtt_ms:.0f}ms (server: {resp['total_ms']:.0f}ms)")
            print(f"  Batch ID:   {resp['batch_id']}")

            for result in resp["results"]:
                idx = result["image_index"]
                img_name = names[idx] if idx < len(names) else f"img_{idx}"
                dets = result["detections"]
                n_det = len(dets)
                ms = result["inference_ms"]

                print(f"\n  [{img_name}] {result['image_w']}×{result['image_h']} — "
                      f"{n_det} detection(s), {ms:.0f}ms")

                for d in dets:
                    if d["confidence"] < conf_filter:
                        continue
                    cx, cy, nw, nh = d["bbox_xywh_norm"]
                    x1, y1, x2, y2 = d["bbox_xyxy"]
                    print(
                        f"    {d['class_name']:<14s} "
                        f"conf={d['confidence']:.2f}  "
                        f"xyxy=[{x1:.0f},{y1:.0f},{x2:.0f},{y2:.0f}]  "
                        f"center=({cx:.3f},{cy:.3f})  "
                        f"size=({nw:.3f}×{nh:.3f})"
                    )

                # Save annotated image if requested
                if save_dir and result["annotated_b64"]:
                    out_path = save_dir / f"annotated_{img_name}"
                    img_bytes = base64.b64decode(result["annotated_b64"])
                    out_path.write_bytes(img_bytes)
                    print(f"    saved → {out_path}")

            print()


def main():
    home = Path.home()
    default_images = home / "shiprouter_ai" / "datasets" / "lars_yolo" / "images" / "val"

    parser = argparse.ArgumentParser(
        description="ShipRouter AI Service — Test Client",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    parser.add_argument("--host", default="shipai.saarcit360.in",
                        help="AI server hostname")
    parser.add_argument("--port", type=int, default=None,
                        help="AI server port (omit for production)")
    parser.add_argument("--scheme", default="wss",
                        choices=["ws", "wss"],
                        help="WebSocket scheme (wss for production, ws for local)")
    parser.add_argument("--images-dir", type=Path, default=default_images,
                        help="Directory of JPEG images to send")
    parser.add_argument("--batch-size", type=int, default=5,
                        help="Images per WebSocket message")
    parser.add_argument("--save-dir", type=Path, default=None,
                        help="Save annotated results to this directory")
    parser.add_argument("--rounds", type=int, default=1,
                        help="Number of batches to send")
    parser.add_argument("--conf", type=float, default=0.0,
                        help="Only display detections above this confidence")
    args = parser.parse_args()

    # Resolve images
    images = sorted(args.images_dir.glob("*.jpg"))
    if not images:
        images = sorted(args.images_dir.glob("*.jpeg"))
    if not images:
        print(f"No JPEG images found in {args.images_dir}", file=sys.stderr)
        sys.exit(1)

    if args.save_dir:
        args.save_dir.mkdir(parents=True, exist_ok=True)

    # Build WebSocket URL
    if args.port:
        ws_url = f"{args.scheme}://{args.host}:{args.port}/ws/infer"
    else:
        ws_url = f"{args.scheme}://{args.host}/ws/infer"

    asyncio.run(send_batch(
        ws_url=ws_url,
        image_paths=images,
        batch_size=args.batch_size,
        save_dir=args.save_dir,
        rounds=args.rounds,
        conf_filter=args.conf,
    ))


if __name__ == "__main__":
    main()
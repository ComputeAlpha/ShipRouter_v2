#!/usr/bin/env python3
"""
Standalone smoke-test + benchmark for a built TensorRT engine.

Loads the engine via Ultralytics (YOLO will transparently use the .engine
through its TensorRT backend), runs it across a directory of JPEGs in
fixed-size batches, and reports per-stage latency + effective FPS.

Usage:
    python tools/test_trt_engine.py \
        --engine models/yolo11m_lars_phase1.engine \
        --images-dir ../shiprouter_ai/deploy/scr_valid \
        --batch 5 --rounds 10 \
        --save-dir benchmarks/annotated

Output sections:
    * per-batch summary    (n images, total ms, breakdown)
    * per-image detections (class, confidence, xyxy)
    * latency stats        (mean / p50 / p95 / max for each stage)
    * effective FPS        (images / wall-clock seconds, warm-up excluded)
"""
from __future__ import annotations

import argparse
import json
import statistics
import sys
import time
from pathlib import Path


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Benchmark a YOLO TensorRT engine on a folder of images.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--engine", type=Path, required=True,
                   help="Path to the .engine file")
    p.add_argument("--images-dir", type=Path, required=True,
                   help="Folder of .jpg/.jpeg test images")
    p.add_argument("--batch", type=int, default=5,
                   help="Batch size (must be <= the batch baked into the engine)")
    p.add_argument("--rounds", type=int, default=5,
                   help="How many batches to run (after warm-up)")
    p.add_argument("--warmup", type=int, default=2,
                   help="Warm-up batches (excluded from stats)")
    p.add_argument("--imgsz", type=int, default=1280,
                   help="Input image size (must match what the engine was built with)")
    p.add_argument("--conf", type=float, default=0.25,
                   help="Detection confidence threshold")
    p.add_argument("--iou", type=float, default=0.5,
                   help="NMS IoU threshold")
    p.add_argument("--device", default="0",
                   help="CUDA device index")
    p.add_argument("--half", action="store_true", default=True,
                   help="Use FP16 (matches a half-precision engine)")
    p.add_argument("--save-dir", type=Path, default=None,
                   help="If set, save annotated frames here")
    p.add_argument("--report", type=Path, default=None,
                   help="If set, write a JSON benchmark report here")
    p.add_argument("--verbose", action="store_true",
                   help="Print per-image detections (otherwise just batch summaries)")
    return p.parse_args()


def collect_images(directory: Path) -> list[Path]:
    images = sorted(directory.glob("*.jpg")) + sorted(directory.glob("*.jpeg"))
    if not images:
        print(f"ERROR: no JPEG images in {directory}", file=sys.stderr)
        sys.exit(1)
    return images


def percentile(values: list[float], q: float) -> float:
    if not values:
        return 0.0
    s = sorted(values)
    k = (len(s) - 1) * q
    f = int(k)
    c = min(f + 1, len(s) - 1)
    if f == c:
        return s[f]
    return s[f] + (s[c] - s[f]) * (k - f)


def fmt_ms(values: list[float]) -> str:
    if not values:
        return "n/a"
    return (f"mean={statistics.mean(values):.1f}  "
            f"p50={percentile(values, 0.50):.1f}  "
            f"p95={percentile(values, 0.95):.1f}  "
            f"max={max(values):.1f}")


def main() -> int:
    args = parse_args()

    if not args.engine.exists():
        print(f"ERROR: engine not found: {args.engine}", file=sys.stderr)
        return 1
    if not args.images_dir.exists():
        print(f"ERROR: images dir not found: {args.images_dir}", file=sys.stderr)
        return 1
    if args.save_dir is not None:
        args.save_dir.mkdir(parents=True, exist_ok=True)

    try:
        from ultralytics import YOLO
    except ImportError as e:
        print(f"ERROR: ultralytics not installed ({e}).", file=sys.stderr)
        return 1

    image_paths = collect_images(args.images_dir)

    print("=" * 70)
    print("TensorRT engine benchmark")
    print("=" * 70)
    print(f"  engine     {args.engine}  ({args.engine.stat().st_size / 1e6:.1f} MB)")
    print(f"  images     {len(image_paths)} from {args.images_dir}")
    print(f"  batch      {args.batch}")
    print(f"  rounds     {args.rounds}  (+ {args.warmup} warm-up)")
    print(f"  imgsz      {args.imgsz}")
    print(f"  conf/iou   {args.conf} / {args.iou}")
    print("=" * 70)

    print("\nLoading engine ...")
    t_load = time.perf_counter()
    model = YOLO(str(args.engine), task="detect")
    load_ms = (time.perf_counter() - t_load) * 1000
    class_names = list(model.names.values()) if isinstance(model.names, dict) \
        else list(model.names)
    print(f"  loaded in {load_ms:.0f} ms, {len(class_names)} classes:")
    for i, name in enumerate(class_names):
        print(f"    {i:>2d}  {name}")

    # Build a circular list of batches so we can run as many rounds as asked.
    batches: list[list[Path]] = []
    for i in range(0, len(image_paths), args.batch):
        chunk = image_paths[i:i + args.batch]
        if len(chunk) == args.batch:
            batches.append(chunk)
    if not batches:
        print(f"ERROR: not enough images ({len(image_paths)}) "
              f"for one full batch of {args.batch}", file=sys.stderr)
        return 1

    total_rounds = args.warmup + args.rounds
    print(f"\nRunning {total_rounds} batches ({args.warmup} warm-up + {args.rounds} timed)\n")

    pre_ms:  list[float] = []
    inf_ms:  list[float] = []
    post_ms: list[float] = []
    batch_wall_ms: list[float] = []
    detections_seen = 0
    timed_images = 0

    for round_idx in range(total_rounds):
        batch = batches[round_idx % len(batches)]
        names = [p.name for p in batch]

        t0 = time.perf_counter()
        results = model.predict(
            source=[str(p) for p in batch],
            imgsz=args.imgsz,
            conf=args.conf,
            iou=args.iou,
            device=args.device,
            half=args.half,
            verbose=False,
        )
        wall_ms = (time.perf_counter() - t0) * 1000

        # Ultralytics records per-stage timing on each result (same dict
        # repeated across the batch in current versions).
        speed = results[0].speed if results else {}
        b_pre  = float(speed.get("preprocess",  0.0))
        b_inf  = float(speed.get("inference",   0.0))
        b_post = float(speed.get("postprocess", 0.0))

        tag = "warmup" if round_idx < args.warmup else f"round {round_idx - args.warmup + 1}"
        n_det = sum(0 if r.boxes is None else len(r.boxes) for r in results)
        print(f"[{tag:>9s}] {len(batch)} imgs  "
              f"wall={wall_ms:6.1f}ms  "
              f"pre={b_pre:5.1f} inf={b_inf:5.1f} post={b_post:5.1f}  "
              f"({n_det} dets total)")

        if round_idx >= args.warmup:
            pre_ms.append(b_pre)
            inf_ms.append(b_inf)
            post_ms.append(b_post)
            batch_wall_ms.append(wall_ms)
            timed_images += len(batch)
            detections_seen += n_det

        if args.verbose or args.save_dir:
            for path, r in zip(batch, results):
                if args.verbose:
                    if r.boxes is None or len(r.boxes) == 0:
                        print(f"    [{path.name}] no detections")
                    else:
                        for b in r.boxes:
                            cid = int(b.cls.item())
                            conf = float(b.conf.item())
                            x1, y1, x2, y2 = b.xyxy[0].tolist()
                            print(f"    [{path.name}] {class_names[cid]:<14s} "
                                  f"conf={conf:.2f} "
                                  f"xyxy=[{x1:.0f},{y1:.0f},{x2:.0f},{y2:.0f}]")
                if args.save_dir:
                    out = args.save_dir / f"annotated_{path.name}"
                    r.save(filename=str(out))

    # ---- Stats ------------------------------------------------------------
    # Ultralytics' speed dict reports PER-IMAGE timing (it divides by batch
    # internally), so inf_ms / pre_ms / post_ms entries are already per-image.
    total_wall_s = sum(batch_wall_ms) / 1000.0
    fps = (timed_images / total_wall_s) if total_wall_s > 0 else 0.0
    per_image_wall = (statistics.mean(batch_wall_ms) / args.batch) if batch_wall_ms else 0.0
    avg_batch_inf_ms = (statistics.mean(inf_ms) * args.batch) if inf_ms else 0.0

    print()
    print("=" * 70)
    print(f"Latency over {args.rounds} timed batch(es), batch={args.batch}")
    print("=" * 70)
    print(f"Per IMAGE (Ultralytics speed dict — pure GPU work):")
    print(f"  preprocess   {fmt_ms(pre_ms)} ms")
    print(f"  inference    {fmt_ms(inf_ms)} ms")
    print(f"  postprocess  {fmt_ms(post_ms)} ms")
    print()
    print(f"Per BATCH ({args.batch} imgs, wall-clock incl. I/O + Python overhead):")
    print(f"  total wall   {fmt_ms(batch_wall_ms)} ms")
    print(f"  pure infer   ~{avg_batch_inf_ms:.1f} ms")
    print()
    print(f"Overall throughput (wall-clock):")
    print(f"  per image    ~{per_image_wall:.1f} ms / image")
    print(f"  fps          {fps:.1f} images/sec")
    print()
    print(f"Detections seen across timed batches: {detections_seen}")
    print("=" * 70)

    if args.report is not None:
        args.report.parent.mkdir(parents=True, exist_ok=True)
        report = {
            "engine": str(args.engine),
            "engine_size_mb": args.engine.stat().st_size / 1e6,
            "batch": args.batch,
            "imgsz": args.imgsz,
            "warmup_rounds": args.warmup,
            "timed_rounds": args.rounds,
            "timed_images": timed_images,
            "detections_total": detections_seen,
            "fps": fps,
            "per_image": {
                "inference_ms_mean": statistics.mean(inf_ms) if inf_ms else 0.0,
                "wall_ms_mean": per_image_wall,
            },
            "batch_ms": {
                "preprocess":  {"mean": statistics.mean(pre_ms) if pre_ms else 0,
                                "p50": percentile(pre_ms, 0.5),
                                "p95": percentile(pre_ms, 0.95),
                                "max": max(pre_ms) if pre_ms else 0},
                "inference":   {"mean": statistics.mean(inf_ms) if inf_ms else 0,
                                "p50": percentile(inf_ms, 0.5),
                                "p95": percentile(inf_ms, 0.95),
                                "max": max(inf_ms) if inf_ms else 0},
                "postprocess": {"mean": statistics.mean(post_ms) if post_ms else 0,
                                "p50": percentile(post_ms, 0.5),
                                "p95": percentile(post_ms, 0.95),
                                "max": max(post_ms) if post_ms else 0},
                "wall":        {"mean": statistics.mean(batch_wall_ms) if batch_wall_ms else 0,
                                "p50": percentile(batch_wall_ms, 0.5),
                                "p95": percentile(batch_wall_ms, 0.95),
                                "max": max(batch_wall_ms) if batch_wall_ms else 0},
            },
        }
        args.report.write_text(json.dumps(report, indent=2))
        print(f"Report written to {args.report}")

    return 0


if __name__ == "__main__":
    sys.exit(main())

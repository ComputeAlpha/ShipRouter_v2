#!/usr/bin/env python3
"""
Build a TensorRT engine from a YOLO .pt checkpoint.

Two-phase pipeline (Orin Nano friendly):
    1. Use Ultralytics to export the model to ONNX and harvest class names
       + stride + task + imgsz metadata.
    2. Free the torch GPU allocator, then spawn `trtexec` in a fresh process
       to build the .engine. This avoids the "Device memory insufficient"
       failures we see when Ultralytics tries to build the engine in-process
       on the 8 GB Orin Nano (torch is still pinning ~2 GB at that point).
    3. Prepend the Ultralytics metadata header to the engine so that the
       runtime can load it with `YOLO(engine_path)` and get the correct
       class names instead of `class0..classN`.

Usage:
    python tools/build_trt_engine.py \
        --weights ../shiprouter_ai/deploy/weights/yolo11m_lars_phase1.pt \
        --output  models/yolo11m_lars_phase1.engine \
        --imgsz 1280 --batch 5 --half
"""
from __future__ import annotations

import argparse
import gc
import json
import shutil
import subprocess
import sys
import time
from pathlib import Path

TRTEXEC_DEFAULT = "/usr/src/tensorrt/bin/trtexec"


def parse_args() -> argparse.Namespace:
    p = argparse.ArgumentParser(
        description="Build a TensorRT engine from a YOLO .pt checkpoint.",
        formatter_class=argparse.ArgumentDefaultsHelpFormatter,
    )
    p.add_argument("--weights", type=Path, required=True,
                   help="Path to the .pt checkpoint (e.g. yolo11m_lars_phase1.pt)")
    p.add_argument("--output", type=Path, required=True,
                   help="Destination .engine path")
    p.add_argument("--imgsz", type=int, default=1280,
                   help="Input image size (square)")
    p.add_argument("--batch", type=int, default=5,
                   help="Fixed batch size baked into the engine")
    p.add_argument("--half", action="store_true", default=True,
                   help="Build an FP16 engine (default: on)")
    p.add_argument("--no-half", dest="half", action="store_false",
                   help="Build an FP32 engine instead of FP16")
    p.add_argument("--workspace-mib", type=int, default=4096,
                   help="TensorRT workspace size in MiB")
    p.add_argument("--device", default="0",
                   help="CUDA device index (used during ONNX export)")
    p.add_argument("--trtexec", type=Path, default=Path(TRTEXEC_DEFAULT),
                   help="Path to the trtexec binary")
    p.add_argument("--keep-onnx", action="store_true",
                   help="Keep the intermediate .onnx file produced during export")
    return p.parse_args()


def export_onnx_and_metadata(weights: Path, imgsz: int, batch: int,
                              half: bool, device: str) -> tuple[Path, dict]:
    """Phase 1 — run Ultralytics export(format='onnx') and grab metadata."""
    from ultralytics import YOLO  # heavy import — keep inside

    model = YOLO(str(weights))
    names: dict = dict(model.names) if model.names else {}
    stride = int(max(model.model.stride)) if hasattr(model.model, "stride") else 32
    task = model.task or "detect"

    print(f"  model classes ({len(names)}): {list(names.values())}")

    print(f"  exporting ONNX (imgsz={imgsz}, batch={batch}, half={half}) ...")
    onnx_path = model.export(
        format="onnx",
        imgsz=imgsz,
        batch=batch,
        half=half,
        device=device,
        simplify=True,
        opset=17,
        verbose=False,
    )
    onnx_path = Path(onnx_path) if isinstance(onnx_path, (str, Path)) \
        else weights.with_suffix(".onnx")
    if not onnx_path.exists():
        raise RuntimeError(f"ONNX export reported success but no file at {onnx_path}")

    metadata = {
        "description": f"Ultralytics {weights.stem} (TRT)",
        "author":      "Ultralytics",
        "task":        task,
        "batch":       batch,
        "imgsz":       [imgsz, imgsz],
        "names":       {int(k): str(v) for k, v in names.items()},
        "stride":      stride,
    }

    # Free torch GPU memory before trtexec runs.
    del model
    try:
        import torch
        torch.cuda.empty_cache()
    except Exception:
        pass
    gc.collect()

    return onnx_path, metadata


def build_engine_with_trtexec(onnx_path: Path, output_raw: Path,
                              workspace_mib: int, half: bool,
                              trtexec: Path) -> None:
    """Phase 2 — invoke trtexec to compile ONNX → .engine in a fresh process."""
    if not trtexec.exists():
        raise FileNotFoundError(
            f"trtexec not found at {trtexec}. Pass --trtexec <path>."
        )

    cmd = [
        str(trtexec),
        f"--onnx={onnx_path}",
        f"--saveEngine={output_raw}",
        f"--memPoolSize=workspace:{workspace_mib}",
    ]
    if half:
        cmd.append("--fp16")

    print(f"  running: {' '.join(cmd)}")
    t0 = time.perf_counter()
    proc = subprocess.run(cmd, capture_output=True, text=True)
    elapsed = time.perf_counter() - t0

    # Stash full log next to the engine for debugging.
    log_path = output_raw.with_suffix(".trtexec.log")
    log_path.write_text(proc.stdout + "\n--- STDERR ---\n" + proc.stderr)

    if proc.returncode != 0:
        tail = "\n".join((proc.stdout + proc.stderr).splitlines()[-20:])
        raise RuntimeError(
            f"trtexec failed (exit {proc.returncode}, {elapsed:.1f}s).\n"
            f"Last lines:\n{tail}\nFull log: {log_path}"
        )
    if not output_raw.exists():
        raise RuntimeError(f"trtexec exited 0 but no engine at {output_raw}")

    print(f"  trtexec OK in {elapsed:.1f}s, raw engine: "
          f"{output_raw.stat().st_size / 1e6:.1f} MB")


def prepend_metadata(raw_engine: Path, output: Path, metadata: dict) -> None:
    """Phase 3 — write a single .engine file: [4-byte meta length][JSON meta][raw engine].

    This is the layout Ultralytics' AutoBackend expects (see
    ultralytics/utils/export/engine.py::serialize_engine_metadata).
    """
    meta_bytes = json.dumps(metadata).encode()
    with output.open("wb") as out, raw_engine.open("rb") as eng:
        out.write(len(meta_bytes).to_bytes(4, byteorder="little", signed=True))
        out.write(meta_bytes)
        shutil.copyfileobj(eng, out, length=1 << 20)


def main() -> int:
    args = parse_args()

    if not args.weights.exists():
        print(f"ERROR: weights not found: {args.weights}", file=sys.stderr)
        return 1

    args.output.parent.mkdir(parents=True, exist_ok=True)

    print("=" * 70)
    print("TensorRT engine build")
    print("=" * 70)
    print(f"  source       {args.weights}")
    print(f"  destination  {args.output}")
    print(f"  imgsz        {args.imgsz}")
    print(f"  batch        {args.batch}")
    print(f"  precision    {'FP16' if args.half else 'FP32'}")
    print(f"  workspace    {args.workspace_mib} MiB")
    print(f"  trtexec      {args.trtexec}")
    print("=" * 70)

    t_total = time.perf_counter()

    # ── Phase 1 ────────────────────────────────────────────────────────────
    print("\n[1/3] exporting ONNX + harvesting metadata")
    try:
        onnx_path, metadata = export_onnx_and_metadata(
            args.weights, args.imgsz, args.batch, args.half, args.device,
        )
    except ImportError as e:
        print(f"ERROR: missing Python deps — {e}", file=sys.stderr)
        print("       Run ./install.sh first, then `source venv/bin/activate`.",
              file=sys.stderr)
        return 1
    print(f"  ONNX: {onnx_path} ({onnx_path.stat().st_size / 1e6:.1f} MB)")

    # ── Phase 2 ────────────────────────────────────────────────────────────
    print("\n[2/3] building TensorRT engine via trtexec")
    raw_engine = args.output.with_suffix(".raw.engine")
    try:
        build_engine_with_trtexec(
            onnx_path, raw_engine,
            workspace_mib=args.workspace_mib,
            half=args.half,
            trtexec=args.trtexec,
        )
    except (RuntimeError, FileNotFoundError) as e:
        print(f"ERROR: {e}", file=sys.stderr)
        return 2

    # ── Phase 3 ────────────────────────────────────────────────────────────
    print("\n[3/3] embedding Ultralytics metadata header")
    prepend_metadata(raw_engine, args.output, metadata)
    raw_engine.unlink(missing_ok=True)

    # Clean up the intermediate ONNX unless asked to keep it.
    if onnx_path.exists() and not args.keep_onnx:
        try:
            onnx_path.unlink()
        except OSError:
            pass

    elapsed = time.perf_counter() - t_total
    size_mb = args.output.stat().st_size / 1e6
    print()
    print("=" * 70)
    print(f"  built {args.output}")
    print(f"  size  {size_mb:.1f} MB")
    print(f"  time  {elapsed:.1f} s (end-to-end)")
    print(f"  classes embedded: {list(metadata['names'].values())}")
    print("=" * 70)
    print()
    print("Next: python tools/test_trt_engine.py "
          f"--engine {args.output} --images-dir <dir>")
    return 0


if __name__ == "__main__":
    sys.exit(main())

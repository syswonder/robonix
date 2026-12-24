#!/usr/bin/env python3
"""Export Ultralytics YOLO11 .pt weights to ONNX for the C++ TensorRT node.

Run from the isolated export venv (scripts/build.sh creates it with
--system-site-packages and installs only `onnx` inside, so the system Python
environment is not modified). Ultralytics settings are redirected to a
package-local config dir and auto-install is disabled.
"""
from __future__ import annotations

import argparse
import os
import shutil
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parent.parent


def main() -> int:
    ap = argparse.ArgumentParser()
    ap.add_argument("--weights", default=str(PKG_ROOT / "weights" / "yolo11n.pt"))
    ap.add_argument("--output", default=str(PKG_ROOT / "weights" / "yolo11n.onnx"))
    ap.add_argument("--imgsz", type=int, default=640)
    ap.add_argument("--opset", type=int, default=17)
    ap.add_argument("--device", type=int, default=0)
    ap.add_argument("--no-fp16", action="store_true",
                    help="export FP32 ONNX instead of FP16")
    args = ap.parse_args()

    # Do not touch ~/.config/Ultralytics, and do not trigger automatic pip install
    cfg_dir = PKG_ROOT / "rbnx-build" / "ultralytics-config"
    cfg_dir.mkdir(parents=True, exist_ok=True)
    os.environ["YOLO_CONFIG_DIR"] = str(cfg_dir)
    os.environ["YOLO_AUTOINSTALL"] = "false"

    from ultralytics import YOLO  # noqa: PLC0415

    weights = Path(args.weights).resolve()
    output = Path(args.output).resolve()
    if not weights.exists():
        raise SystemExit(f"weights not found: {weights}")

    model = YOLO(str(weights))
    kwargs = dict(
        format="onnx",
        imgsz=args.imgsz,
        opset=args.opset,
        simplify=False,
        dynamic=False,
    )
    if not args.no_fp16:
        # TensorRT 11 strongly-typed network: precision follows ONNX dtype,
        # so export FP16 directly (requires GPU).
        kwargs.update(quantize=16, device=args.device)

    exported = Path(model.export(**kwargs)).resolve()
    if exported != output:
        output.parent.mkdir(parents=True, exist_ok=True)
        shutil.move(str(exported), str(output))
    print(output)
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

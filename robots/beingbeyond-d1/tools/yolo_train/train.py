#!/usr/bin/env python3
"""
YOLO OBB training script

Usage:
    conda activate bb_gpu          # env with ultralytics + CUDA
    python tools/yolo_train/train.py

Output:
    tools/yolo_train/runs/train/weights/best.pt   (trained weights)
Copy best.pt to the skill's models/ to run inference on the robot (see this directory's README.md).
"""
from __future__ import annotations
import os, warnings
warnings.filterwarnings("ignore")

from ultralytics import YOLO

HERE = os.path.dirname(os.path.abspath(__file__))

if __name__ == "__main__":
    model = YOLO("yolo11x-obb.pt")  # auto-downloaded on first run (~56MB)

    model.train(
        data=os.path.join(HERE, "data.yaml"),
        imgsz=640,
        epochs=1000,
        batch=8,
        workers=4,
        close_mosaic=10,
        device="0",
        amp=False,
        optimizer="SGD",
        plots=False,       # skip PR-curve plotting (matplotlib font bug)
        project=os.path.join(HERE, "runs"),
        name="train",
    )

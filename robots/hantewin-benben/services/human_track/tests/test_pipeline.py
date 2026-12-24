"""human_track 离线验证：C++ TensorRT 检测进程端到端。

不需要 atlas / 真机 / 相机，直接用包内 TensorRT engine + 测试图验证
rbnx-build/bin/human_track_node 的检测与基准模式。
运行：
    cd service-human-track
    python3 tests/test_pipeline.py
"""
from __future__ import annotations

import json
import subprocess
import tempfile
import unittest
from pathlib import Path

PKG_ROOT = Path(__file__).resolve().parent.parent


class TestCppDetector(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        cls.binary = PKG_ROOT / "rbnx-build" / "bin" / "human_track_node"
        cls.engine = PKG_ROOT / "weights" / "yolo11n.fp16.engine"
        cls.image = PKG_ROOT / "tests" / "fixtures" / "bus.jpg"
        if not cls.binary.exists():
            raise unittest.SkipTest("rbnx-build/bin/human_track_node 未构建")
        if not cls.engine.exists():
            raise unittest.SkipTest("weights/yolo11n.fp16.engine 不存在")
        if not cls.image.exists():
            raise unittest.SkipTest("测试图 tests/fixtures/bus.jpg 不存在")

    def test_bus_image_detections(self):
        proc = subprocess.run(
            [str(self.binary), "--engine", str(self.engine),
             "--test-image", str(self.image), "--conf", "0.25"],
            capture_output=True, text=True, timeout=120,
        )
        self.assertEqual(proc.returncode, 0, proc.stderr)
        dets = json.loads(proc.stdout)["detections"]
        self.assertGreaterEqual(len(dets), 3, "bus.jpg 应检测到 >=3 个人")

        import cv2
        img = cv2.imread(str(self.image))
        h, w = img.shape[:2]
        for d in dets:
            self.assertLessEqual(d["x1"], d["x2"])
            self.assertLessEqual(d["y1"], d["y2"])
            self.assertGreaterEqual(d["x1"], 0.0)
            self.assertGreaterEqual(d["y1"], 0.0)
            self.assertLessEqual(d["x2"], w)
            self.assertLessEqual(d["y2"], h)
        largest = max(dets, key=lambda d: (d["x2"] - d["x1"]) * (d["y2"] - d["y1"]))
        center_x = (largest["x1"] + largest["x2"]) / 2.0
        self.assertGreaterEqual(center_x, 0.0)
        self.assertLessEqual(center_x, w)

    def test_bench_mode_smoke(self):
        with tempfile.TemporaryDirectory() as tmp:
            target = Path(tmp) / "bus.jpg"
            target.write_bytes(self.image.read_bytes())
            proc = subprocess.run(
                [str(self.binary), "--engine", str(self.engine),
                 "--bench-dir", tmp, "--bench-seconds", "1", "--bench-seed", "1"],
                capture_output=True, text=True, timeout=120,
            )
            self.assertEqual(proc.returncode, 0, proc.stderr)
            summary = json.loads(proc.stdout.strip().splitlines()[-1])
            self.assertEqual(summary["type"], "bench_summary")
            self.assertGreater(summary["frames"], 0)
            self.assertGreater(summary["fps"], 0.0)


if __name__ == "__main__":
    unittest.main(verbosity=2)

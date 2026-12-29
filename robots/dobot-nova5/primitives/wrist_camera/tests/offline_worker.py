# SPDX-License-Identifier: MulanPSL-2.0
"""Run the installed worker with synthetic pixels and local test sockets only."""
import os
import runpy
import sys
import time
from types import SimpleNamespace

import grpc
import numpy as np

sys.modules["handeye.cli"] = None
sys.modules["handeye.robot"] = None
sys.modules["robonix_device_guard"] = None
sys.modules["pyorbbecsdk"] = None

from handeye.camera import Camera

from nova5_wrist import feedback


def open_camera(self, config):
    self.backend = "orbbec"
    self.config = config
    self.identity = dict(config, name="Orbbec Gemini 336L")
    self.last_frame_metadata = {}
    self.handle = SimpleNamespace(wait_for_frames=lambda timeout: None, stop=lambda: None)


def read(self):
    time.sleep(0.07)
    self.last_frame_metadata = {"sdk_device_timestamp_us": time.monotonic_ns() // 1000}
    return np.full((6, 8, 3), [5, 20, 220], dtype=np.uint8), time.time()


Camera.__init__ = open_camera
Camera.read = read
feedback._channel = lambda _: grpc.insecure_channel(os.environ["TEST_SOCKET"])
runpy.run_module("wrist_rgb.capture_rgb", run_name="__main__")

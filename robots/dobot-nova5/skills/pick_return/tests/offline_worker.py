# SPDX-License-Identifier: MulanPSL-2.0
"""Exercise the installed worker with synthetic images and an in-process VLM substitute."""
import base64
import io
import json
import os
import sys
import time
from types import SimpleNamespace

import cv2
import grpc
import numpy as np

sys.modules["wrist_rgb"] = None
sys.modules["handeye.robot"] = None
sys.modules["pyorbbecsdk"] = None
from nova5_wrist import feedback
from pick_return import client, model_api, run, runtime


def respond(request, timeout):
    body = json.loads(request.data)
    assert body["model"] == "test/vision"
    content = body["messages"][0]["content"]
    decision = {"decision": "proceed", "reason": "simulated observation"}
    if len(content) == 2:
        data = base64.b64decode(content[1]["image_url"]["url"].split(",")[1])
        frame = cv2.imdecode(np.frombuffer(data, np.uint8), cv2.IMREAD_COLOR)
        assert frame.shape == (480, 640, 3)
        assert "640x480" in content[0]["text"]
        y, x = np.where(frame[:, :, 2] > 200)
        left, right, top, bottom = map(int, (x.min(), x.max(), y.min(), y.max()))
        decision.update(object="box", top_corners_px=[
            [left, top], [right, top], [right, bottom], [left, bottom]
        ])
    respond.count += 1
    if str(respond.count) == os.environ.get("TEST_DECLINE_VIEW"):
        decision.update(decision="abort", reason="unclear view")
    if os.environ.get("TEST_INVALID_CORNERS"):
        decision["top_corners_px"] = [[1, 1]] * 4
    message = {"content": json.dumps(decision)}
    return io.StringIO(json.dumps({"choices": [{"message": message}]}))


respond.count = 0
feedback._channel = lambda _: grpc.insecure_channel(os.environ["TEST_SOCKET"])
model_api.build_opener = lambda *_: SimpleNamespace(open=respond)
rate = int(os.environ["TEST_CLOCK_RATE"])
if rate != 1:
    client.time = runtime.time = run.time = SimpleNamespace(
        monotonic=lambda: time.monotonic() * rate,
        sleep=lambda seconds: time.sleep(seconds / rate),
        time_ns=time.time_ns,
    )
run.main()

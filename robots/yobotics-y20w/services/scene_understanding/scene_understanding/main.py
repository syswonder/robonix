#!/usr/bin/env python3
from __future__ import annotations

import base64
import logging
import os
import threading
import time
from typing import Any

import cv2
import requests
from cv_bridge import CvBridge
from sensor_msgs.msg import Image

from robonix_api import ATLAS, Deferred, Ok, Service
from robonix_api.atlas_types import Transport

from scene_understanding_mcp import DescribeScene_Request, DescribeScene_Response


logging.basicConfig(
    level=logging.INFO,
    format="[scene_understanding] %(levelname)s %(message)s",
)
log = logging.getLogger("scene_understanding")


service = Service(
    id="scene_understanding",
    namespace="robonix/service/vision",
)

bridge = CvBridge()

state: dict[str, Any] = {
    "camera_provider_id": "realsense_camera",
    "camera_channel": None,
    "subscription": None,
    "input_topic": "",

    "latest_frame": None,
    "latest_frame_id": "",
    "latest_frame_time": 0.0,
    "frame_count": 0,

    "upstream": "https://dashscope.aliyuncs.com/compatible-mode/v1",
    "model": "qwen3-vl-plus",
    "timeout_sec": 45.0,
    "jpeg_quality": 85,

    "prompt": (
        "Describe the visible scene in concise Chinese. Include people, key objects, "
        "clear paths, obstacles and potential hazards. State uncertainty explicitly. "
        "Do not guess precise distances from a single image."
    ),

    "lock": threading.Lock(),
}


DEFAULTS = {key: state[key] for key in ("camera_provider_id", "upstream", "model", "prompt")}


def image_callback(msg: Image) -> None:
    try:
        bgr = bridge.imgmsg_to_cv2(
            msg,
            desired_encoding="bgr8",
        )

        frame = bgr.copy()

        with state["lock"]:
            state["latest_frame"] = frame
            state["latest_frame_id"] = str(msg.header.frame_id)
            state["latest_frame_time"] = time.monotonic()
            state["frame_count"] += 1

            frame_count = int(state["frame_count"])

        if frame_count % 150 == 0:
            log.info(
                "received %d camera frames, shape=%s",
                frame_count,
                frame.shape,
            )

    except Exception:
        log.exception("failed to receive RGB camera frame")


def encode_frame_as_data_url(frame) -> str:
    quality = int(state["jpeg_quality"])

    ok, encoded = cv2.imencode(
        ".jpg",
        frame,
        [int(cv2.IMWRITE_JPEG_QUALITY), quality],
    )

    if not ok:
        raise RuntimeError("OpenCV failed to encode camera frame as JPEG")

    jpeg_bytes = encoded.tobytes()
    image_base64 = base64.b64encode(jpeg_bytes).decode("ascii")

    log.info(
        "encoded frame as JPEG: bytes=%d quality=%d",
        len(jpeg_bytes),
        quality,
    )

    return f"data:image/jpeg;base64,{image_base64}"


def extract_response_text(body: dict[str, Any]) -> str:
    choices = body.get("choices")

    if not isinstance(choices, list) or not choices:
        raise RuntimeError(
            "No choices in the model response"
        )

    message = choices[0].get("message", {})
    content = message.get("content", "")

    if isinstance(content, str):
        text = content.strip()
        if text:
            return text

    if isinstance(content, list):
        parts: list[str] = []

        for item in content:
            if not isinstance(item, dict):
                continue

            text = item.get("text")
            if isinstance(text, str) and text.strip():
                parts.append(text.strip())

        if parts:
            return "\n".join(parts)

    raise RuntimeError(
        "The model returned empty content"
    )


def call_qwen_vl(image_data_url: str) -> str:
    api_key = (os.getenv("DASHSCOPE_API_KEY") or os.getenv("VLM_API_KEY", "")).strip()

    if not api_key:
        raise RuntimeError(
            "Set DASHSCOPE_API_KEY or VLM_API_KEY"
        )

    upstream = str(state["upstream"]).rstrip("/")
    if not upstream.startswith("https://"):
        raise ValueError("The vision endpoint must use HTTPS")
    model = str(state["model"])
    prompt = str(state["prompt"])
    timeout_sec = float(state["timeout_sec"])

    url = f"{upstream}/chat/completions"

    payload = {
        "model": model,
        "messages": [
            {
                "role": "user",
                "content": [
                    {
                        "type": "image_url",
                        "image_url": {
                            "url": image_data_url,
                        },
                    },
                    {
                        "type": "text",
                        "text": prompt,
                    },
                ],
            }
        ],
        "temperature": 0.2,
        "max_tokens": 500,
    }

    headers = {
        "Authorization": f"Bearer {api_key}",
        "Content-Type": "application/json",
    }

    start_time = time.monotonic()

    response = requests.post(
        url,
        headers=headers,
        json=payload,
        allow_redirects=False,
        timeout=(8.0, timeout_sec),
    )

    elapsed = time.monotonic() - start_time

    if response.status_code < 200 or response.status_code >= 300:
        raise RuntimeError(
            f"Qwen VL HTTP {response.status_code}"
        )

    try:
        body = response.json()
    except ValueError as exc:
        raise RuntimeError(
            "Qwen VL returned invalid JSON"
        ) from exc

    description = extract_response_text(body)

    log.info(
        "Qwen VL completed: model=%s elapsed=%.2fs chars=%d",
        model,
        elapsed,
        len(description),
    )

    return description


def get_latest_frame(wait_sec: float = 3.0):
    deadline = time.monotonic() + wait_sec

    while time.monotonic() < deadline:
        with state["lock"]:
            latest = state["latest_frame"]

            if latest is not None and time.monotonic() - state["latest_frame_time"] <= 1.0:
                return latest.copy()

        time.sleep(0.05)

    return None


@service.mcp(
    "robonix/service/vision/describe_scene",
    description=(
        "Set enable=true to describe the view ahead, including visible objects and obstacles. "
        "The tool captures a frame and returns a Chinese description in detail. "
        "No separate camera snapshot is needed. With enable=false, the tool skips analysis "
        "and sends no image."
    ),
)
def describe_scene(
    req: DescribeScene_Request,
) -> DescribeScene_Response:
    if not req.enable:
        return DescribeScene_Response(
            success=True,
            enabled=False,
            detail="Scene analysis skipped.",
            input_topic=str(state["input_topic"]),
        )

    try:
        frame = get_latest_frame(wait_sec=3.0)

        if frame is None:
            return DescribeScene_Response(
                success=False,
                enabled=False,
                detail=(
                    "No RGB image received. Check that "
                    "realsense_camera is active."
                ),
                input_topic=str(state["input_topic"]),
            )

        image_data_url = encode_frame_as_data_url(frame)
        description = call_qwen_vl(image_data_url)

        return DescribeScene_Response(
            success=True,
            enabled=True,
            detail=description,
            input_topic=str(state["input_topic"]),
        )

    except requests.Timeout:
        log.warning("Qwen VL request timed out")

        return DescribeScene_Response(
            success=False,
            enabled=False,
            detail="The vision request timed out.",
            input_topic=str(state["input_topic"]),
        )

    except Exception as exc:
        log.warning("Scene description failed (%s)", type(exc).__name__)

        return DescribeScene_Response(
            success=False,
            enabled=False,
            detail="Scene description failed. Check the model and camera configuration.",
            input_topic=str(state["input_topic"]),
        )


@service.on_init
def on_init(cfg: dict):
    for key in ("camera_provider_id", "upstream", "model", "prompt"):
        value = str(cfg.get(key, "")).strip()
        state[key] = value or DEFAULTS[key]
    state["timeout_sec"] = float(cfg.get("timeout_sec", 45.0))
    state["jpeg_quality"] = max(50, min(int(cfg.get("jpeg_quality", 85)), 95))
    return Ok()


@service.on_activate
def on_activate():
    provider_id = str(state["camera_provider_id"])

    candidates = ATLAS.find_capability(
        contract_id="robonix/primitive/camera/rgb",
        provider_id=provider_id,
        transport=Transport.ROS2,
    )

    if not candidates:
        return Deferred(
            f"waiting for RGB camera primitive provider={provider_id}"
        )

    camera_capability = candidates[0]

    channel = service.connect_capability(
        camera_capability,
        "robonix/primitive/camera/rgb",
        Transport.ROS2,
    )

    state["camera_channel"] = channel
    state["input_topic"] = channel.endpoint

    subscription = service.create_subscription(
        contract_id="robonix/primitive/camera/rgb",
        topic=channel.endpoint,
        msg_type=Image,
        callback=image_callback,
        qos="best_effort",
        declare=False,
    )

    state["subscription"] = subscription

    log.info(
        "connected camera provider=%s topic=%s",
        camera_capability.provider_id,
        channel.endpoint,
    )

    return Ok()


@service.on_deactivate
def on_deactivate():
    with state["lock"]:
        state["latest_frame"] = None

    log.info("deactivated")
    return Ok()


@service.on_shutdown
def on_shutdown():
    with state["lock"]:
        state["latest_frame"] = None

    log.info("shutdown")
    return Ok()


def main() -> int:
    service.run()
    return 0


if __name__ == "__main__":
    raise SystemExit(main())

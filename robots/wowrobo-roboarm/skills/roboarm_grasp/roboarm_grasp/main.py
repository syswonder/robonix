#!/usr/bin/env python3


from __future__ import annotations

import logging
import os
import threading
import time
from pathlib import Path
from typing import Any

import cv2
import numpy as np
from robonix_api import ATLAS, Err, Ok, Skill
from roboarm_core.arm.robonix_arm import RobonixArm
from roboarm_core.config import init_config
from roboarm_core.llm.catch_by_llm import (
    grasp_all_by_instruction,
    grasp_by_instruction,
    place_by_instruction,
)
from roboarm_core.cv2_display import destroy_all_windows
from roboarm_core.vision.detect_viz import is_dev_mode
from sensor_msgs.msg import Image

log = logging.getLogger("roboarm_grasp")

skill = Skill(id="roboarm_grasp", namespace="robonix/skill/roboarm_grasp")

_cfg: dict[str, Any] = {}
_pkg_root: Path | None = None
_arm: RobonixArm | None = None
_latest_bgr: np.ndarray | None = None
_latest_bgr_received = 0.0
_frame_lock = threading.Lock()
_rgb_sub = None


def _resolve_pkg_root(cfg: dict) -> Path:
    raw = cfg.get("package_root") or os.environ.get("RBNX_PACKAGE_ROOT")
    if raw:
        path = Path(str(raw)).resolve()
        if not path.is_dir():
            raise ValueError(f"package_root does not exist: {path}")
        return path
    return Path(__file__).resolve().parent.parent


def _resolve_topic(contract_id: str, *, timeout_s: float = 30.0) -> str:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        caps = ATLAS.find_capability(contract_id=contract_id, transport="ros2")
        if caps:
            with skill.connect_capability(caps[0], contract_id, "ros2") as ch:
                if ch.endpoint:
                    return ch.endpoint
        time.sleep(1.0)
    raise TimeoutError(f"ROS2 capability not found in Atlas: {contract_id}")


def _ros_rgb_to_bgr(msg: Image) -> np.ndarray:
    if msg.encoding == "rgb8":
        rgb = np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3)
        return cv2.cvtColor(rgb, cv2.COLOR_RGB2BGR)
    if msg.encoding == "bgr8":
        return np.frombuffer(msg.data, dtype=np.uint8).reshape(msg.height, msg.width, 3).copy()
    raise ValueError(f"Unsupported image encoding: {msg.encoding}")


def _on_rgb(msg: Image) -> None:
    global _latest_bgr, _latest_bgr_received
    try:
        bgr = _ros_rgb_to_bgr(msg)
    except Exception as exc:
        log.warning("Failed to decode camera frame: %s", exc)
        return
    with _frame_lock:
        _latest_bgr = bgr
        _latest_bgr_received = time.monotonic()


def _get_bgr_frame(timeout_s: float = 5.0) -> np.ndarray | None:
    deadline = time.monotonic() + timeout_s
    while time.monotonic() < deadline:
        with _frame_lock:
            if _latest_bgr is not None and time.monotonic() - _latest_bgr_received <= 1.0:
                return _latest_bgr.copy()
        time.sleep(0.05)
    return None


def _setup_arm() -> None:
    global _arm
    assert _pkg_root is not None
    assets_root = Path(_cfg.get("assets_dir") or _pkg_root / "assets")
    joint_command_topic = _resolve_topic("robonix/primitive/arm/joint_command")
    joint_states_topic = _resolve_topic("robonix/primitive/arm/joint_states")
    _arm = RobonixArm(
        joint_names=_cfg.get(
            "joint_names",
            ["joint1", "joint2", "joint3", "joint4", "joint5", "gripper"],
        ),
        arm_offset=_cfg["arm_offset"],
        assets_root=assets_root,
        joint_command_topic=joint_command_topic,
        joint_states_topic=joint_states_topic,
        gripper_open_width_m=float(_cfg.get("gripper_open_width_m", 0.080)),
        motion_steps=int(_cfg.get("motion_steps", 20)),
    )
    _arm.connect()
    _arm.move_to_home(gripper_open_0to1=1, block_until_reach=True)


def _setup_camera() -> None:
    global _rgb_sub
    from robonix_api.ros import RosBackend

    rgb_topic = _resolve_topic("robonix/primitive/camera/rgb")
    _rgb_sub = RosBackend.get().create_subscription(
        Image, rgb_topic, _on_rgb, "reliable"
    )
    if not RosBackend.get().wait_for_topic(rgb_topic, Image, timeout_s=30.0):
        raise TimeoutError(f"Timed out waiting for camera rgb on {rgb_topic}")


@skill.on_init
def init(cfg: dict):
    global _cfg, _pkg_root
    _cfg = dict(cfg)

    try:
        _pkg_root = _resolve_pkg_root(_cfg)
    except ValueError as exc:
        return Err(str(exc))

    if _cfg.get("arm_offset") is None:
        return Err("arm_offset is required in skill config")

    config_yaml = _cfg.get("config_yaml") or str(_pkg_root / "config" / "config_zh.yaml")
    assets_dir = _cfg.get("assets_dir") or str(_pkg_root / "assets")
    try:
        init_config(config_yaml, assets_root=assets_dir)
    except (FileNotFoundError, OSError) as exc:
        return Err(f"Failed to load config: {exc}")

    arm_id = str(_cfg.get("arm_provider_id", "roboarm_arm"))
    camera_id = str(_cfg.get("camera_provider_id", "orbbec_camera_roboarm"))
    if not ATLAS.find_capability(
        contract_id="robonix/primitive/arm/joint_command", provider_id=arm_id
    ):
        log.warning("roboarm_arm joint_command not found yet; will retry on activate")
    if not ATLAS.find_capability(
        contract_id="robonix/primitive/camera/rgb", provider_id=camera_id
    ):
        log.warning("orbbec camera rgb not found yet; will retry on activate")

    log.info("roboarm_grasp initialized (package_root=%s)", _pkg_root)
    return Ok()


@skill.on_activate
def activate():
    try:
        _setup_arm()
        _setup_camera()
    except Exception as exc:
        return Err(f"Failed to connect primitives: {exc}")
    log.info("roboarm_grasp activated")
    return Ok()


@skill.on_deactivate
def deactivate():
    global _arm, _rgb_sub, _latest_bgr
    if _arm is not None:
        try:
            _arm.move_to_home(gripper_open_0to1=1, block_until_reach=True)
            _arm.disconnect_arm()
        except Exception as exc:
            log.warning("Error while disconnecting arm: %s", exc)
        _arm = None
    _rgb_sub = None
    with _frame_lock:
        _latest_bgr = None
    if is_dev_mode():
        destroy_all_windows()
    log.info("roboarm_grasp deactivated")
    return Ok()


try:
    from roboarm_grasp_mcp import (  # type: ignore
        ClassifyAndGrasp_Request,
        ClassifyAndGrasp_Response,
        GraspAllByInstruction_Request,
        GraspAllByInstruction_Response,
        GraspByInstruction_Request,
        GraspByInstruction_Response,
        PlaceByInstruction_Request,
        PlaceByInstruction_Response,
    )
    from std_msgs_mcp import String
except ImportError:  # pragma: no cover
    ClassifyAndGrasp_Request = ClassifyAndGrasp_Response = None  # type: ignore
    GraspAllByInstruction_Request = GraspAllByInstruction_Response = None  # type: ignore
    GraspByInstruction_Request = GraspByInstruction_Response = None  # type: ignore
    PlaceByInstruction_Request = PlaceByInstruction_Response = None  # type: ignore
    String = None  # type: ignore


def _format_grasp_result(instruction: str, result: dict[str, Any]) -> tuple[bool, str, str]:
    success = result.get("status") == "success" and result.get("grasp_success")
    target = str(result.get("target", "") or "")
    method = result.get("method", "llm")
    msg = (
        f"Detection: {method}; Instruction: {instruction}; Target: {target or 'none'}; "
        f"Result: {result.get('status')}"
    )
    if result.get("detected_count") is not None:
        msg += (
            f"; detected {result['detected_count']} objects, "
            f"grasped {result.get('grasped_count', 0)} objects"
        )
    if result.get("reason"):
        msg += f"; {result['reason']}"
    return bool(success), msg, target


def _format_place_result(instruction: str, result: dict[str, Any]) -> tuple[bool, str]:
    success = result.get("status") == "success" and result.get("place_success")
    target = result.get("target", "")
    msg = (
        f"Instruction: {instruction}; Target: {target or 'none'}; "
        f"Result: {result.get('status')}"
    )
    if result.get("reason"):
        msg += f"; {result['reason']}"
    return bool(success), msg


def _execute_grasp_by_instruction(instruction: str) -> tuple[bool, str, str]:
    from queue import Queue

    if _arm is None:
        raise RuntimeError("skill is not activated")

    result = grasp_by_instruction(
        None, instruction, Queue(), arm=_arm, get_frame=_get_bgr_frame
    )
    return _format_grasp_result(instruction, result)


def _execute_place_by_instruction(
    instruction: str,
    class_name: str = "",
) -> tuple[bool, str]:
    if _arm is None:
        raise RuntimeError("skill is not activated")

    result = place_by_instruction(instruction, _arm, class_name=class_name)
    return _format_place_result(instruction, result)


def _execute_grasp_all_by_instruction(instruction: str) -> tuple[bool, str, str]:
    from queue import Queue

    if _arm is None:
        raise RuntimeError("skill is not activated")

    result = grasp_all_by_instruction(
        None,
        instruction,
        Queue(),
        arm=_arm,
        get_frame=_get_bgr_frame,
    )
    success = result.get("status") == "success" and result.get("grasp_success")
    target = str(result.get("target", "") or "")
    method = result.get("method", "llm")
    msg = (
        f"Batch detection: {method}; Instruction: {instruction}; Target: {target or 'none'}; "
        f"Result: {result.get('status')}"
    )
    if result.get("detected_count") is not None:
        msg += (
            f"; detected {result['detected_count']} objects, "
            f"grasped {result.get('grasped_count', 0)} objects"
        )
    if result.get("reason"):
        msg += f"; {result['reason']}"
    return bool(success), msg, target


if ClassifyAndGrasp_Request is not None:

    @skill.mcp("robonix/skill/roboarm_grasp/classify_and_grasp")
    def classify_and_grasp(
        req: ClassifyAndGrasp_Request,
    ) -> ClassifyAndGrasp_Response:
        categories = [
            (item.data or "").strip()
            for item in (req.categories or [])
            if (item.data or "").strip()
        ]
        if not categories:
            return ClassifyAndGrasp_Response(
                success=False,
                message=String(data="categories must not be empty"),
            )

        all_ok = True
        details: list[str] = []
        for category in categories:
            instruction = f"Grasp all {category}"
            ok, msg, _target = _execute_grasp_all_by_instruction(instruction)
            details.append(f"{category}: {'OK' if ok else 'FAIL'} ({msg})")
            if not ok:
                all_ok = False

        summary = f"Classified {len(categories)} categories; " + "; ".join(details)
        return ClassifyAndGrasp_Response(
            success=all_ok,
            message=String(data=summary),
        )


if GraspAllByInstruction_Request is not None:

    @skill.mcp("robonix/skill/roboarm_grasp/grasp_all_by_instruction")
    def grasp_all_by_instruction_tool(
        req: GraspAllByInstruction_Request,
    ) -> GraspAllByInstruction_Response:
        if _arm is None:
            raise RuntimeError("skill is not activated")

        instruction = (req.instruction.data or "").strip()
        if not instruction:
            return GraspAllByInstruction_Response(
                success=False,
                message=String(data="instruction must not be empty"),
                class_name=String(data=""),
            )

        ok, msg, class_name = _execute_grasp_all_by_instruction(instruction)
        return GraspAllByInstruction_Response(
            success=ok,
            message=String(data=msg),
            class_name=String(data=class_name),
        )


if GraspByInstruction_Request is not None:

    @skill.mcp("robonix/skill/roboarm_grasp/grasp_by_instruction")
    def grasp_by_instruction_tool(
        req: GraspByInstruction_Request,
    ) -> GraspByInstruction_Response:
        if _arm is None:
            raise RuntimeError("skill is not activated")

        instruction = (req.instruction.data or "").strip()
        if not instruction:
            return GraspByInstruction_Response(
                success=False,
                message=String(data="instruction must not be empty"),
                class_name=String(data=""),
            )

        ok, msg, class_name = _execute_grasp_by_instruction(instruction)
        return GraspByInstruction_Response(
            success=ok,
            message=String(data=msg),
            class_name=String(data=class_name),
        )


if PlaceByInstruction_Request is not None:

    @skill.mcp("robonix/skill/roboarm_grasp/place_by_instruction")
    def place_by_instruction_tool(
        req: PlaceByInstruction_Request,
    ) -> PlaceByInstruction_Response:
        if _arm is None:
            raise RuntimeError("skill is not activated")

        instruction = (req.instruction.data or "").strip()
        class_name = (req.class_name.data or "").strip()
        if not instruction and not class_name:
            return PlaceByInstruction_Response(
                success=False,
                message=String(
                    data="Provide instruction (placement target, e.g. box) or class_name"
                ),
            )

        ok, msg = _execute_place_by_instruction(instruction, class_name)
        return PlaceByInstruction_Response(
            success=ok,
            message=String(data=msg),
        )


if __name__ == "__main__":
    logging.basicConfig(level=logging.INFO)
    skill.run()

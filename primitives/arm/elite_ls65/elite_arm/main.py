#!/usr/bin/env python3
# SPDX-License-Identifier: Apache-2.0
"""Elite LS65 arm primitive — standard robonix/primitive/arm/* over ROS 2."""

from __future__ import annotations

import logging
import os
import threading
import time
from dataclasses import replace
from typing import Any

from robonix_api import Err, Ok, Primitive

from .controller import Arm
from .kinematics import tcp_to_pose_components
from .settings import Settings
from .sim import SimBackend
from .sdk import EliteSdkBackend

_pick_runtime = None

JOINT_STATES = "robonix/primitive/arm/joint_states"
END_POSE = "robonix/primitive/arm/end_pose"
JOINT_COMMAND = "robonix/primitive/arm/joint_command"
POS_COMMAND = "robonix/primitive/arm/pos_command"

logging.basicConfig(
    level=os.environ.get("ELITE_ARM_LOG_LEVEL", "INFO"),
    format="[elite_arm] %(message)s",
)
log = logging.getLogger("elite_arm")

_INSTANCE = os.environ.get("RBNX_INSTANCE_NAME", "elite_arm")
provider = Primitive(id=_INSTANCE, namespace="robonix/primitive/arm")

settings: Settings | None = None
arm: Arm | None = None
backend: Any = None
publishers: dict = {}
subscriptions: dict = {}
declared: set = set()
worker: threading.Thread | None = None
stop_event = threading.Event()


def _ros_python_available() -> bool:
    try:
        import geometry_msgs.msg  # noqa: F401
        import rclpy  # noqa: F401
        return True
    except ImportError:
        return False


def make_backend(s: Settings):
    if s.transport == "sim":
        return SimBackend(s)
    return EliteSdkBackend(s)


def on_joint_command(msg):
    try:
        if msg.header.frame_id and msg.header.frame_id != settings.base_frame:
            raise ValueError(f"frame_id must be empty or {settings.base_frame}")
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if stamp <= 0:
            raise ValueError("joint commands need a current header stamp")
        if len(msg.velocity) or len(msg.effort):
            raise ValueError("velocity and effort fields are not supported")
        if set(msg.name) != set(settings.joint_names):
            raise ValueError("joint names do not match deployment config")
        arm.command_joints(list(msg.name), list(msg.position), stamp)
    except Exception as exc:
        log.error("joint_command rejected: %s", exc)


def on_pos_command(msg):
    try:
        arm.command_pose(msg)
    except Exception as exc:
        log.error("pos_command rejected: %s", exc)


def publish(sample, clock):
    from geometry_msgs.msg import Pose
    from sensor_msgs.msg import JointState

    js = JointState()
    js.header.stamp = clock.now().to_msg()
    js.header.frame_id = settings.base_frame
    js.name = list(settings.joint_names)
    js.position = list(sample.positions)
    js.velocity = list(sample.velocities)
    publishers[JOINT_STATES].publish(js)

    xyz, quat = tcp_to_pose_components(sample.tcp)
    pose = Pose()
    pose.position.x, pose.position.y, pose.position.z = xyz
    pose.orientation.x, pose.orientation.y, pose.orientation.z, pose.orientation.w = quat
    publishers[END_POSE].publish(pose)


def poll(clock):
    while not stop_event.is_set():
        began = time.monotonic()
        try:
            publish(arm.refresh(), clock)
        except Exception as exc:
            log.error("feedback failed: %s", exc)
        stop_event.wait(max(0.0, 1.0 / settings.poll_hz - (time.monotonic() - began)))


def bind_ros():
    from geometry_msgs.msg import Pose
    from rclpy.duration import Duration
    from rclpy.qos import DurabilityPolicy, QoSProfile, ReliabilityPolicy
    from sensor_msgs.msg import JointState

    for contract, leaf, msg_type in (
        (JOINT_STATES, "joint_states", JointState),
        (END_POSE, "end_pose", Pose),
    ):
        if contract not in publishers:
            publishers[contract] = provider.create_publisher(
                contract, topic=settings.topic(leaf), msg_type=msg_type, qos="reliable"
            )
    if not settings.motion_enabled:
        return
    qos = QoSProfile(
        depth=1,
        reliability=ReliabilityPolicy.RELIABLE,
        durability=DurabilityPolicy.VOLATILE,
        lifespan=Duration(seconds=1),
    )
    for contract, leaf, msg_type, callback in (
        (JOINT_COMMAND, "joint_command", JointState, on_joint_command),
        (POS_COMMAND, "pos_command", Pose, on_pos_command),
    ):
        if contract not in subscriptions:
            subscriptions[contract] = provider.create_subscription(
                contract,
                topic=settings.topic(leaf),
                msg_type=msg_type,
                callback=callback,
                qos=qos,
                declare=False,
            )
        if contract not in declared:
            provider.declare_ros2_topic(contract, settings.topic(leaf), qos="reliable")
            declared.add(contract)


@provider.on_init
def init(cfg):
    global settings
    try:
        parsed = Settings.parse(cfg)
        if parsed.motion_enabled and parsed.transport == "sdk":
            if os.environ.get("ELITE_ENABLE_MOTION") != "1":
                log.warning(
                    "motion_enabled requested but ELITE_ENABLE_MOTION!=1; starting in read-only mode"
                )
                parsed = replace(parsed, motion_enabled=False)
    except Exception as exc:
        return Err(f"invalid elite_arm config: {exc}")
    settings = parsed
    log.info(
        "configured %s transport, motion %s, host %s",
        settings.transport,
        settings.motion_enabled,
        settings.host,
    )
    return Ok()


@provider.on_activate
def activate():
    global arm, backend, worker, _pick_runtime
    from robonix_api.ros import RosBackend

    if arm is not None and arm.active:
        return Ok()
    try:
        backend = make_backend(settings)
        candidate = Arm(settings, backend)
        candidate.connect()
        candidate.activate()
        arm = candidate
        if settings.pick_trial:
            log.info("pick_trial enabled (native_pose MCP)")
        if _ros_python_available():
            bind_ros()
            stop_event.clear()
            worker = threading.Thread(
                target=poll,
                args=(RosBackend.get().node.get_clock(),),
                name="elite-arm-feedback",
                daemon=True,
            )
            worker.start()
        else:
            log.warning(
                "ROS 2 Python is unavailable (source /opt/ros/humble/setup.bash); "
                "joint_states/end_pose are disabled; pick uses MCP"
            )
    except Exception as exc:
        log.error("activation failed: %s", exc)
        if backend is not None:
            try:
                backend.close()
            except Exception:
                pass
        return Err(f"elite_arm activation failed: {exc}")
    return Ok()


@provider.on_deactivate
def deactivate():
    global worker, arm, backend
    if arm is not None:
        try:
            arm.deactivate()
        except Exception as exc:
            return Err(f"deactivate failed: {exc}")
    stop_event.set()
    if worker is not None:
        worker.join(timeout=5)
        if worker.is_alive():
            return Err("feedback worker did not stop")
        worker = None
    if backend is not None:
        try:
            backend.close()
        except Exception as exc:
            log.error("backend close: %s", exc)
        backend = None
    arm = None
    return Ok()


@provider.on_shutdown
def shutdown():
    return deactivate()


from . import pick_trial as _pick_trial_mod

_pick_runtime = _pick_trial_mod.register(provider, lambda: settings, lambda: arm)

if __name__ == "__main__":
    provider.run()

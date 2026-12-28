# SPDX-License-Identifier: Apache-2.0
"""R550 chassis bridge. The Wheeltec ROS workspace owns the serial port."""

import json
import math
import os
from pathlib import Path
import signal
import subprocess
import threading
import time

import yaml
import chassis_pb2
import rclpy
import std_msgs_pb2
from geometry_msgs.msg import Twist
from nav_msgs.msg import Odometry
from rclpy.signals import SignalHandlerOptions
from sensor_msgs.msg import Imu
from robonix_api import Err, Ok, Primitive

from .motion import execute

provider = Primitive(
    id=os.getenv("RBNX_INSTANCE_NAME", "r550_chassis"),
    namespace="robonix/primitive/chassis",
)
DEFAULTS = yaml.safe_load((Path(__file__).parents[1] / "config.spec").read_text())[
    "config"
]
children = []
node = publisher = None
stopped = threading.Event()
stopped.set()
motion = threading.Lock()


def child_exited():
    return any(p.poll() is not None for p in children)


def launch(cfg):
    z = float(cfg["base_to_link_z"])
    if not math.isfinite(z):
        raise ValueError("invalid base_to_link_z")
    for key in ("enable_imu_filter", "enable_joint_state_pub", "enable_ekf"):
        if not isinstance(cfg[key], bool):
            raise ValueError(f"{key} must be boolean")
    params = cfg.get("imu_filter_config")
    if cfg["enable_imu_filter"] and params and not Path(params).is_file():
        raise ValueError("IMU filter config file missing")
    yield ["launch", "turn_on_wheeltec_robot", "base_serial.launch.py"]
    for child, height in (("base_link", z), ("gyro_link", 0)):
        yield [
            "run",
            "tf2_ros",
            "static_transform_publisher",
            "--z",
            str(height),
            "--frame-id",
            "base_footprint",
            "--child-frame-id",
            child,
        ]
    if cfg["enable_joint_state_pub"]:
        yield ["run", "joint_state_publisher", "joint_state_publisher"]
    if cfg["enable_imu_filter"]:
        args = ["run", "imu_filter_madgwick", "imu_filter_madgwick_node"]
        if params:
            args.extend(["--ros-args", "--params-file", params])
        yield args
    if cfg["enable_ekf"]:
        yield [
            "launch",
            "turn_on_wheeltec_robot",
            "wheeltec_ekf.launch.py",
            "carto_slam:=false",
        ]


def wait_for_feedback(imu, odom, timeout):
    pending = {imu, odom}
    subscriptions = []
    try:
        for topic, msg in ((imu, Imu), (odom, Odometry)):
            subscriptions.append(
                node.create_subscription(
                    msg, topic, lambda _, t=topic: pending.discard(t), 1
                )
            )
        deadline = time.monotonic() + timeout
        while pending:
            if child_exited():
                raise RuntimeError("Wheeltec process exited during startup")
            if time.monotonic() >= deadline:
                raise TimeoutError(f"missing feedback on {sorted(pending)}")
            rclpy.spin_once(node, timeout_sec=0.1)
    finally:
        for sub in subscriptions:
            node.destroy_subscription(sub)


@provider.on_init
def init(cfg):
    global node, publisher
    if node is not None:
        return Err("already initialized")
    try:
        cfg = DEFAULTS | cfg
        timeout = float(cfg["sentinel_timeout_s"])
        if not math.isfinite(timeout) or timeout <= 0:
            raise ValueError("invalid sentinel_timeout_s")
        imu = cfg["imu_topic"]
        odom = cfg["odom_topic_name"]
        cmd = cfg["cmd_vel_topic"]
        if len({imu, odom, cmd}) != 3 or not all(
            t.startswith("/") for t in (imu, odom, cmd)
        ):
            raise ValueError("expected distinct absolute ROS topics")
        rclpy.init(args=[], signal_handler_options=SignalHandlerOptions.NO)
        node = rclpy.create_node("r550_chassis")
        publisher = node.create_publisher(Twist, cmd, 1)
        for args in launch(cfg):
            children.append(subprocess.Popen(["ros2", *args], start_new_session=True))
        wait_for_feedback(imu, odom, timeout)
        for contract, topic in (
            ("imu/imu", imu),
            ("chassis/odom", odom),
            ("chassis/twist_in", cmd),
        ):
            provider.declare_ros2_topic(
                "robonix/primitive/" + contract, topic=topic, qos="reliable"
            )
        return Ok()
    except Exception as exc:
        shutdown()
        return Err(str(exc))


@provider.on_activate
def activate():
    if publisher is None or child_exited():
        return Err("chassis unavailable")
    stopped.clear()
    return Ok()


@provider.on_deactivate
def deactivate():
    stopped.set()
    with motion:
        return Ok()


@provider.on_shutdown
def shutdown():
    global node, publisher
    deactivate()
    while children:
        proc = children.pop()
        try:
            os.killpg(proc.pid, signal.SIGTERM)
            deadline = time.monotonic() + 3
            while time.monotonic() < deadline:
                proc.poll()
                os.killpg(proc.pid, 0)
                time.sleep(0.05)
            os.killpg(proc.pid, signal.SIGKILL)
        except ProcessLookupError:
            pass
        proc.wait()
    if node is not None:
        node.destroy_node()
    publisher = node = None
    if rclpy.ok():
        rclpy.shutdown()
    return Ok()


def response(status, **details):
    return chassis_pb2.ExecuteMoveCommand_Response(
        status=std_msgs_pb2.String(data=json.dumps({"status": status, **details}))
    )


def check_motion():
    if stopped.is_set() or child_exited():
        raise RuntimeError("chassis inactive")
    if (
        node.count_publishers(publisher.topic_name) != 1
        or not publisher.get_subscription_count()
    ):
        raise RuntimeError("velocity topic busy or disconnected")


@provider.grpc("robonix/primitive/chassis/move")
def move(
    req: chassis_pb2.ExecuteMoveCommand_Request, context=None
) -> chassis_pb2.ExecuteMoveCommand_Response:
    if not motion.acquire(blocking=False):
        return response("error", error="motion in progress")
    try:
        check_motion()
        execute(req.command, publisher, Twist, stopped, context, check_motion)
        return response("done")
    except Exception as exc:
        return response("error", error=str(exc))
    finally:
        motion.release()


if __name__ == "__main__":
    provider.run()

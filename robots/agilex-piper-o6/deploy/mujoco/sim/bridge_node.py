#!/usr/bin/env python3
"""Bridge the Piper + LinkerHand MuJoCo sim to the ROS 2 graph used by Robonix.

Adapted from syswonder/robot-agilex-ranger_with_piper_mujoco sim/bridge/bridge_node.py
(see ../reference/). Differences from the reference (desktop arm only; no chassis, LiDAR, or camera):

  Kept:    /clock, /joint_states, /arm/joint_states_single, /arm/end_pose,
           /sim/task_objects, /arm/joint_command, /arm/pos_command, /sim/reset
  Removed: /odom, /scan, point cloud, IMU, RGB-D camera, pick state machine, chassis TF / static mount

The protocol matches the reference implementation: the bridge is the WebSocket server (default :8765,
overridden to :8775 by run_bridge.sh) and the simulation is the client; the health check defaults to
http://:8766/health (8776 via run_bridge.sh). Joint TF is published by the shared robot_description
primitive from the canonical URDF (../../urdf/roboarm.urdf); this deployment no longer starts
robot_state_publisher (see ../ros/run_bridge.sh).
"""
from __future__ import annotations

import asyncio
import json
import os
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer
from typing import Any

import rclpy
from builtin_interfaces.msg import Time as RosTime
from geometry_msgs.msg import Pose
from rclpy.executors import ExternalShutdownException
from rclpy.node import Node
from rclpy.qos import DurabilityPolicy, HistoryPolicy, QoSProfile, ReliabilityPolicy
from rosgraph_msgs.msg import Clock
from sensor_msgs.msg import JointState
from std_msgs.msg import Empty, String
import websockets

LATCHED_QOS = QoSProfile(
    reliability=ReliabilityPolicy.RELIABLE,
    durability=DurabilityPolicy.TRANSIENT_LOCAL,
    history=HistoryPolicy.KEEP_LAST,
    depth=1,
)


def stamp(seconds: float) -> RosTime:
    """Convert a floating-point simulation timestamp to a ROS timestamp."""
    value = max(0.0, float(seconds))
    sec = int(value)
    return RosTime(sec=sec, nanosec=int((value - sec) * 1_000_000_000))


def set_quaternion(target: Any, quaternion_wxyz: list[float]) -> None:
    """Copy a MuJoCo wxyz quaternion into a ROS xyzw message field."""
    if len(quaternion_wxyz) != 4:
        quaternion_wxyz = [1.0, 0.0, 0.0, 0.0]
    target.w, target.x, target.y, target.z = map(float, quaternion_wxyz)


class BridgeState:
    """Thread-safe connection diagnostics shared with the health server."""

    def __init__(self) -> None:
        self.lock = threading.Lock()
        self.connected = False
        self.backend = ""
        self.environment = ""
        self.last_frame_wall_time = 0.0
        self.frames: dict[str, int] = {}

    def record(self, kind: str) -> None:
        """Record one received simulator frame."""
        with self.lock:
            self.last_frame_wall_time = time.time()
            self.frames[kind] = self.frames.get(kind, 0) + 1

    def snapshot(self) -> dict[str, Any]:
        """Return JSON-compatible health information."""
        with self.lock:
            age = time.time() - self.last_frame_wall_time if self.last_frame_wall_time else None
            return {
                "ok": self.connected and age is not None and age < 3.0,
                "runtimeConnected": self.connected,
                "backend": self.backend,
                "environment": self.environment,
                "lastFrameAgeSec": age,
                "frames": dict(self.frames),
            }


class HealthHandler(BaseHTTPRequestHandler):
    """Serve bridge status without adding another Python web dependency."""

    state: BridgeState

    def do_GET(self) -> None:  # noqa: N802
        payload = json.dumps(self.state.snapshot()).encode()
        self.send_response(200 if self.path in ("/", "/health") else 404)
        self.send_header("Content-Type", "application/json")
        self.send_header("Content-Length", str(len(payload)))
        self.end_headers()
        self.wfile.write(payload)

    def log_message(self, _format: str, *_args: Any) -> None:
        return


class MujocoRosBridge(Node):
    """Publish simulator state as standard ROS messages and forward commands."""

    def __init__(self, shared_state: BridgeState) -> None:
        super().__init__("mujoco_robonix_bridge")
        self.shared_state = shared_state
        self.loop: asyncio.AbstractEventLoop | None = None
        self.websocket: Any = None
        self.sequence = 0
        self.last_sim_time = 0.0

        self.clock_pub = self.create_publisher(Clock, "/clock", 10)
        self.joints_pub = self.create_publisher(JointState, "/arm/joint_states_single", 20)
        self.standard_joints_pub = self.create_publisher(JointState, "/joint_states", 20)
        self.end_pose_pub = self.create_publisher(Pose, "/arm/end_pose", 20)
        self.object_state_pub = self.create_publisher(String, "/sim/task_objects", 10)
        self.create_subscription(JointState, "/arm/joint_command", self._on_arm_command, 20)
        self.create_subscription(Pose, "/arm/pos_command", self._on_pose_command, 10)
        self.create_subscription(Empty, "/sim/reset", self._on_reset, 10)

    def send(self, payload: dict[str, Any]) -> None:
        """Schedule a command on the asyncio thread from an rclpy callback."""
        if self.loop is None or self.websocket is None:
            return
        self.sequence += 1
        payload["sequence"] = self.sequence
        asyncio.run_coroutine_threadsafe(self.websocket.send(json.dumps(payload)), self.loop)

    def _on_arm_command(self, msg: JointState) -> None:
        self.send({"type": "arm_joint_command", "names": list(msg.name), "positions": list(msg.position)})

    def _on_pose_command(self, msg: Pose) -> None:
        self.send({
            "type": "arm_pose_command",
            "position": [msg.position.x, msg.position.y, msg.position.z],
            "quaternion": [msg.orientation.w, msg.orientation.x, msg.orientation.y, msg.orientation.z],
        })

    def _on_reset(self, _msg: Empty) -> None:
        self.send({"type": "reset"})

    def receive(self, payload: dict[str, Any]) -> None:
        """Route one simulator protocol frame to its ROS publisher."""
        kind = str(payload.get("type", ""))
        self.shared_state.record(kind)
        if kind == "state":
            self._publish_state(payload)
        elif kind == "pick_status":
            pass  # No grasp backend; keep the protocol frame for compatibility

    def _publish_state(self, payload: dict[str, Any]) -> None:
        sim_time = float(payload.get("simulationTime", 0.0))
        self.last_sim_time = sim_time
        at = stamp(sim_time)
        self.clock_pub.publish(Clock(clock=at))

        arm = payload.get("robot", {}).get("arm") or {}
        joints = JointState()
        joints.header.stamp, joints.header.frame_id = at, "base_link"
        joints.name = list(arm.get("names") or [])
        joints.position = [float(value) for value in arm.get("positions") or []]
        joints.velocity = [float(value) for value in arm.get("velocities") or []]
        self.joints_pub.publish(joints)
        self.standard_joints_pub.publish(joints)

        end = arm.get("endPose")
        if end:
            pose = Pose()
            pose.position.x, pose.position.y, pose.position.z = map(float, end["position"])
            set_quaternion(pose.orientation, end["quaternion"])
            self.end_pose_pub.publish(pose)

        self.object_state_pub.publish(String(data=json.dumps(
            payload.get("robot", {}).get("objects") or [], separators=(",", ":"))))


async def websocket_main(node: MujocoRosBridge, host: str, port: int) -> None:
    """Accept one active simulator runtime and replace stale sessions deterministically."""
    node.loop = asyncio.get_running_loop()

    async def handle(websocket: Any) -> None:
        if node.websocket is not None and node.websocket is not websocket:
            await node.websocket.close(4001, "replaced by a newer simulator runtime")
        node.websocket = websocket
        node.shared_state.connected = True
        try:
            async for raw in websocket:
                try:
                    payload = json.loads(raw)
                except (json.JSONDecodeError, TypeError):
                    continue
                if payload.get("type") == "hello":
                    node.shared_state.environment = str(payload.get("environment", ""))
                    node.shared_state.backend = str(payload.get("backend") or "native")
                    node.get_logger().info(
                        f"runtime connected: backend={node.shared_state.backend} "
                        f"environment={node.shared_state.environment} "
                        f"mode={payload.get('visualMode')}"
                    )
                else:
                    try:
                        node.receive(payload)
                    except Exception:  # noqa: BLE001 - a single failed frame must not drop the runtime connection
                        node.get_logger().exception("failed to process frame %r", payload.get("type"))
        finally:
            if node.websocket is websocket:
                node.websocket = None
                node.shared_state.connected = False
                node.get_logger().warning("simulator runtime disconnected; actuators hold last target")

    async with websockets.serve(handle, host, port, max_size=4 * 1024 * 1024, ping_interval=10, ping_timeout=10):
        await asyncio.Future()


def main() -> None:
    """Start ROS, health HTTP, and WebSocket runtimes with clean shutdown."""
    rclpy.init()
    state = BridgeState()
    node = MujocoRosBridge(state)

    # rclpy.init swallows SIGTERM (it only shuts down the context, leaving the main thread stuck in asyncio).
    # Override it here for a clean exit: SystemExit is raised on the main thread -> asyncio.run unwinds -> finally cleanup.
    import signal
    import sys
    signal.signal(signal.SIGTERM, lambda *_: sys.exit(0))

    def spin_ros() -> None:
        try:
            rclpy.spin(node)
        except ExternalShutdownException:
            pass

    ros_thread = threading.Thread(target=spin_ros, daemon=True)
    ros_thread.start()
    HealthHandler.state = state
    health = ThreadingHTTPServer((os.environ.get("BRIDGE_BIND", "0.0.0.0"), int(os.environ.get("BRIDGE_HEALTH_PORT", "8766"))), HealthHandler)
    threading.Thread(target=health.serve_forever, daemon=True).start()
    try:
        asyncio.run(websocket_main(node, os.environ.get("BRIDGE_BIND", "0.0.0.0"), int(os.environ.get("BRIDGE_WS_PORT", "8765"))))
    except KeyboardInterrupt:
        pass
    finally:
        health.shutdown()
        node.destroy_node()
        rclpy.shutdown()
        ros_thread.join(timeout=2)


if __name__ == "__main__":
    main()

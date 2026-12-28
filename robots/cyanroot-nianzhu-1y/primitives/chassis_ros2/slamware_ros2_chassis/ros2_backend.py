"""Device side through the vendor ROS 2 SDK node (backend "ros2").

This module turns the vendor node's topics and services into the
``ChassisBackend`` interface. It works on plain dicts (ROS message fields);
the rclpy plumbing lives in ros2_transport.py, so this logic is testable
without ROS.

Vendor facts this module relies on:
* the node publishes "connected" on its state topic while the device is up;
* the first velocity message only creates the vendor's velocity action, later
  ones set the velocity, so stopping sends a zero velocity and a cancel;
* the node reports neither the e-stop nor the end of a navigation action, so
  the end of a run is judged here from the map pose and the measured motion
  (config keys ``nav_*``); a run judged failed is also cancelled on the device;
* the node reports no navigation speed ceiling: ``nav_max_linear_mps`` must be
  configured, otherwise navigation is refused (spec V1, N1).
"""
from __future__ import annotations

import math
from typing import Callable, Dict, List, Optional, Protocol

from .backend import (BackendError, ChassisBackend, GridSample, HealthSample, ImuSample,
                      NavState, OdomSample, Pose2D, ScanPoint, wrap_angle)
from .clock import MonotonicClock
from .config import Config

# Vendor endpoints under ``vendor_node``: key -> (name suffix, message type).
TOPICS_IN = {
    "odom": ("odom", "nav_msgs/msg/Odometry"),
    "scan": ("scan", "sensor_msgs/msg/LaserScan"),
    "pose": ("robot_pose", "geometry_msgs/msg/PoseStamped"),
    "map": ("map", "nav_msgs/msg/OccupancyGrid"),
    "imu": ("imu_raw_data", "sensor_msgs/msg/Imu"),
    "basic": ("robot_basic_state", "slamware_ros_sdk/msg/RobotBasicState"),
    "state": ("state", "std_msgs/msg/String"),
}
TOPICS_OUT = {
    "move_to": ("move_to", "slamware_ros_sdk/msg/MoveToRequest"),
    "cancel": ("cancel_action", "slamware_ros_sdk/msg/CancelActionRequest"),
    "set_pose": ("set_pose", "geometry_msgs/msg/Pose"),
    "clear_map": ("clear_map", "slamware_ros_sdk/msg/ClearMapRequest"),
    "map_update": ("set_map_update", "slamware_ros_sdk/msg/SetMapUpdateRequest"),
}
TWIST_TYPE = "geometry_msgs/msg/Twist"
GET_MAP_TYPE = "slamware_ros_sdk/srv/SyncGetStcm"
SET_MAP_TYPE = "slamware_ros_sdk/srv/SyncSetStcm"
# Vendor MoveOptionFlag bits: milestone | precise | with yaw (as its own goal handler).
MOVE_FLAGS = 2 | 16 | 32
EXPLORER_MAP = 0                     # vendor MapKind of the navigation map


class Transport(Protocol):
    def subscribe(self, topic: str, msg_type: str, callback: Callable[[dict], None]) -> None: ...
    def publish(self, topic: str, msg_type: str, fields: dict) -> None: ...
    def call(self, service: str, srv_type: str, fields: dict, timeout: float) -> dict: ...


def _yaw(q: dict) -> float:
    x, y, z, w = (q.get(k, 0.0) for k in ("x", "y", "z", "w"))
    return math.atan2(2.0 * (w * z + x * y), 1.0 - 2.0 * (y * y + z * z))


def _pose_fields(pose: Pose2D) -> dict:
    return {"position": {"x": pose.x, "y": pose.y, "z": 0.0},
            "orientation": {"x": 0.0, "y": 0.0, "z": math.sin(pose.yaw / 2.0),
                            "w": math.cos(pose.yaw / 2.0)}}


class Ros2Backend(ChassisBackend):
    def __init__(self, cfg: Config, transport: Optional[Transport] = None, clock=None) -> None:
        if transport is None:
            from .ros2_transport import RclpyTransport
            transport = RclpyTransport()
        self._cfg = cfg
        self._t = transport
        self._clock = clock or MonotonicClock()
        self._latest: Dict[str, tuple] = {}            # key -> (receive time, fields)
        self._mode_request: Optional[tuple] = None     # (time, mapping enabled)
        self._goal: Optional[Pose2D] = None
        self._nav = NavState.IDLE
        self._settle_since: Optional[float] = None
        self._stall_since: Optional[float] = None
        for key, (suffix, msg_type) in TOPICS_IN.items():
            self._t.subscribe(self._name(suffix), msg_type, self._store(key))

    # -- plumbing -------------------------------------------------------------------
    def _name(self, suffix: str) -> str:
        return f"{self._cfg.vendor_node.rstrip('/')}/{suffix}"

    def _store(self, key: str) -> Callable[[dict], None]:
        def callback(fields: dict) -> None:
            self._latest[key] = (self._clock.now(), fields)
        return callback

    def _get(self, key: str) -> Optional[dict]:
        entry = self._latest.get(key)
        return None if entry is None else entry[1]

    def _send(self, key: str, fields: dict) -> None:
        suffix, msg_type = TOPICS_OUT[key]
        self._t.publish(self._name(suffix), msg_type, fields)

    def _require(self) -> None:
        if not self.connected():
            raise BackendError("vendor node not publishing")

    def _fresh(self, key: str) -> bool:
        entry = self._latest.get(key)
        return entry is not None and \
            self._clock.now() - entry[0] <= self._cfg.device_timeout_sec

    # -- ChassisBackend -------------------------------------------------------------
    def connected(self) -> bool:
        state = self._get("state")
        up = self._fresh("state") and state is not None and state.get("data") == "connected"
        return up or self._fresh("odom")

    def send_velocity(self, vx: float, vy: float, wz: float) -> None:
        self._require()
        self._t.publish(self._cfg.vendor_cmd_vel_topic, TWIST_TYPE,
                        {"linear": {"x": vx, "y": vy, "z": 0.0},
                         "angular": {"x": 0.0, "y": 0.0, "z": wz}})

    def stop(self) -> None:
        self._require()
        self.send_velocity(0.0, 0.0, 0.0)
        self._send("cancel", {})
        if self._nav == NavState.RUNNING:
            self._nav = NavState.CANCELLED

    def odom(self) -> Optional[OdomSample]:
        self._require()
        msg = self._get("odom")
        if msg is None:
            return None
        pose, twist = msg["pose"]["pose"], msg["twist"]["twist"]
        return OdomSample(Pose2D(pose["position"]["x"], pose["position"]["y"],
                                 _yaw(pose["orientation"])),
                          twist["linear"]["x"], twist["linear"]["y"], twist["angular"]["z"])

    def health(self) -> HealthSample:
        self._require()
        basic = self._get("basic") or {}
        return HealthSample(battery_percent=float(basic.get("battery_percentage", -1)),
                            charging=bool(basic.get("is_charging", False)))

    def scan_points(self) -> Optional[List[ScanPoint]]:
        self._require()
        msg = self._get("scan")
        if msg is None:
            return None
        start, step = msg["angle_min"], msg["angle_increment"]
        low, high = msg["range_min"], msg["range_max"]
        return [(start + i * step, r, math.isfinite(r) and low <= r <= high)
                for i, r in enumerate(msg["ranges"])]

    def imu(self) -> Optional[ImuSample]:
        self._require()
        msg = self._get("imu")
        if msg is None:
            return None
        vec = lambda v: (v["x"], v["y"], v["z"])  # noqa: E731
        q = msg["orientation"]
        known = msg["orientation_covariance"][0] != -1.0 and any(
            q[k] != 0.0 for k in ("x", "y", "z", "w"))
        return ImuSample((q["x"], q["y"], q["z"], q["w"]) if known else None,
                         vec(msg["angular_velocity"]), vec(msg["linear_acceleration"]))

    def nav_max_mps(self) -> Optional[float]:
        self._require()
        return None

    def move_to(self, goal: Pose2D, speed_mps: float) -> None:
        self._require()
        self._goal, self._nav = goal, NavState.RUNNING
        self._settle_since, self._stall_since = None, self._clock.now()
        self._publish_goal(speed_mps)

    def set_nav_speed(self, speed_mps: float) -> None:
        self._require()
        if self._nav == NavState.RUNNING:
            self._publish_goal(speed_mps)

    def cancel_action(self) -> None:
        self._require()
        self._send("cancel", {})
        if self._nav == NavState.RUNNING:
            self._nav = NavState.CANCELLED

    def nav_state(self) -> str:
        self._require()
        if self._nav == NavState.RUNNING:
            self._judge_run()
        return self._nav

    def map_pose(self) -> Optional[Pose2D]:
        self._require()
        msg = self._get("pose")
        if msg is None:
            return None
        pose = msg["pose"]
        return Pose2D(pose["position"]["x"], pose["position"]["y"], _yaw(pose["orientation"]))

    def grid(self) -> Optional[GridSample]:
        self._require()
        msg = self._get("map")
        if msg is None:
            return None
        info = msg["info"]
        origin = info["origin"]["position"]
        return GridSample(info["resolution"], info["width"], info["height"],
                          origin["x"], origin["y"], tuple(msg["data"]))

    def get_map_bytes(self) -> bytes:
        self._require()
        reply = self._t.call(self._cfg.vendor_get_map_service, GET_MAP_TYPE, {},
                             self._cfg.service_timeout_sec)
        return bytes(reply.get("raw_stcm", b""))

    def set_map_bytes(self, blob: bytes, pose: Optional[Pose2D]) -> None:
        self._require()
        seed = pose or self.map_pose() or Pose2D()
        self._t.call(self._cfg.vendor_set_map_service, SET_MAP_TYPE,
                     {"raw_stcm": list(blob), "robot_pose": _pose_fields(seed)},
                     self._cfg.service_timeout_sec)

    def set_pose(self, pose: Pose2D) -> None:
        self._require()
        self._send("set_pose", _pose_fields(pose))

    def clear_map(self) -> None:
        self._require()
        self._send("clear_map", {"kind": {"kind": EXPLORER_MAP}})

    def set_mapping(self, enabled: bool) -> None:
        self._require()
        self._send("map_update", {"kind": {"kind": EXPLORER_MAP}, "enabled": enabled})
        self._mode_request = (self._clock.now(), enabled)

    def mapping_enabled(self) -> bool:
        self._require()
        entry = self._latest.get("basic")
        request = self._mode_request
        if request is not None and (entry is None or entry[0] < request[0]):
            return request[1]                      # device has not reported since
        if entry is None:
            raise BackendError("mode not reported yet")
        return bool(entry[1].get("is_map_building_enabled", False))

    # -- navigation end ---------------------------------------------------------------
    def _publish_goal(self, speed_mps: float) -> None:
        ceiling = self._cfg.nav_max_linear_mps
        ratio = min(1.0, max(0.0, speed_mps / ceiling)) if ceiling else 0.0
        goal = self._goal
        self._send("move_to", {"location": {"x": goal.x, "y": goal.y, "z": 0.0},
                               "options": {"opt_flags": {"flags": MOVE_FLAGS},
                                           "speed_ratio": {"is_valid": True, "value": ratio}},
                               "yaw": goal.yaw})

    def _judge_run(self) -> None:
        """Success: within tolerance of the goal and still for nav_settle_sec.
        Failure: still, away from the goal, for nav_stall_sec (then cancelled)."""
        cfg, now = self._cfg, self._clock.now()
        pose, odom = self.map_pose(), self.odom()
        if pose is None or odom is None:
            return
        still = abs(odom.vx) < cfg.nav_still_linear_mps and \
            abs(odom.vy) < cfg.nav_still_linear_mps and abs(odom.wz) < cfg.nav_still_angular_rps
        goal = self._goal
        at_goal = math.hypot(goal.x - pose.x, goal.y - pose.y) <= cfg.nav_goal_tolerance_m and \
            abs(wrap_angle(goal.yaw - pose.yaw)) <= math.radians(cfg.nav_goal_yaw_tolerance_deg)
        if not still:
            self._settle_since = None
            self._stall_since = now
            return
        if at_goal:
            self._settle_since = self._settle_since if self._settle_since is not None else now
            if now - self._settle_since >= cfg.nav_settle_sec:
                self._nav = NavState.SUCCEEDED
            return
        self._settle_since = None
        if now - self._stall_since >= cfg.nav_stall_sec:
            self._nav = NavState.FAILED
            self._send("cancel", {})

"""Which Robonix contracts this package serves and how each maps to the core.

package_manifest.yaml declares the contracts; this table binds them to code.
tests/unit/test_package.py keeps the two lists identical.
"""
from __future__ import annotations

import json
import math
from typing import Any, Callable, Dict, NamedTuple, Optional


class Rpc(NamedTuple):
    idl: str                                   # "<pkg>/srv/<Name>.srv" in Robonix capabilities
    call: Callable[[Any, dict], dict]          # (core, request fields) -> reply fields


class TopicOut(NamedTuple):
    msg_type: str                              # ROS 2 type, "<pkg>/msg/<Name>"
    suffix: str                                # topic name under topic_prefix
    read: Callable[[Any], Optional[dict]]      # core -> ROS message fields, or None
    period_key: str = "publish_period_sec"     # config key of the publish period


def _goal(req: dict) -> tuple:
    goal = req.get("goal", {})
    pose = goal.get("pose", {})
    p, q = pose.get("position", {}), pose.get("orientation", {})
    x, y, z, w = (q.get(k, 0.0) for k in "xyz"), q.get("w", 1.0)
    qx, qy, qz = x
    yaw = math.atan2(2.0 * (w * qz + qx * qy), 1.0 - 2.0 * (qy * qy + qz * qz))
    return p.get("x", 0.0), p.get("y", 0.0), yaw, goal.get("header", {}).get("frame_id", "")


def _quat(yaw: float) -> dict:
    return {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2.0), "w": math.cos(yaw / 2.0)}


def _load(core, r: dict) -> dict:
    pose = (r.get("x", 0.0), r.get("y", 0.0), r.get("theta", 0.0)) \
        if r.get("has_initial_pose") else None
    return core.map_call("load_map", r.get("map_id", ""), r.get("mode", ""), pose)


RPC: Dict[str, Rpc] = {
    "robonix/primitive/chassis/move": Rpc(
        "chassis/srv/ExecuteMoveCommand.srv",
        lambda c, r: {"status": {"data": json.dumps(c.move(r.get("command", {})))}}),
    "robonix/primitive/health/state": Rpc(
        "health/srv/GetHealthState.srv", lambda c, r: {"state": c.health()}),
    "robonix/service/navigation/navigate": Rpc(
        "navigation/srv/Navigate.srv", lambda c, r: c.navigate(*_goal(r))),
    "robonix/service/navigation/navigate/status": Rpc(
        "navigation/srv/GetNavigationStatus.srv", lambda c, r: c.nav_status(r.get("run_id", ""))),
    "robonix/service/navigation/navigate/cancel": Rpc(
        "navigation/srv/CancelNavigation.srv", lambda c, r: c.nav_cancel(r.get("run_id", ""))),
    "robonix/service/navigation/set_speed_limit": Rpc(
        "navigation/srv/SetNavigationSpeedLimit.srv",
        lambda c, r: c.set_speed_limit(r.get("percentage", 0.0), r.get("run_id", ""),
                                       bool(r.get("persist")))),
    "robonix/service/navigation/get_speed_limit": Rpc(
        "navigation/srv/GetNavigationSpeedLimit.srv", lambda c, r: c.get_speed_limit()),
    "robonix/service/navigation/adjust_speed": Rpc(
        "navigation/srv/AdjustNavigationSpeed.srv",
        lambda c, r: c.adjust_speed(r.get("direction", ""), r.get("run_id", ""),
                                    bool(r.get("persist")))),
    "robonix/service/map/save_map": Rpc(
        "map/srv/SaveMap.srv",
        lambda c, r: c.map_call("save_map", r.get("map_id", ""), r.get("note", ""))),
    "robonix/service/map/load_map": Rpc("map/srv/LoadMap.srv", _load),
    "robonix/service/map/list_maps": Rpc(
        "map/srv/ListMaps.srv", lambda c, r: c.map_call("list_maps")),
    "robonix/service/map/delete_map": Rpc(
        "map/srv/DeleteMap.srv", lambda c, r: c.map_call("delete_map", r.get("map_id", ""))),
    "robonix/service/map/switch_mode": Rpc(
        "map/srv/SwitchMode.srv", lambda c, r: c.map_call("switch_mode", r.get("mode", ""))),
    "robonix/service/map/get_mode": Rpc("map/srv/GetMode.srv", lambda c, r: c.map_call("get_mode")),
    "robonix/service/map/get_pose": Rpc("map/srv/GetPose.srv", lambda c, r: c.map_call("get_pose")),
    "robonix/service/map/pose_estimate": Rpc(
        "map/srv/PoseEstimate.srv",
        lambda c, r: c.map_call("pose_estimate", r.get("x", 0.0), r.get("y", 0.0),
                                r.get("theta", 0.0), r.get("cov_xy", 0.0),
                                r.get("cov_theta", 0.0))),
    "robonix/service/map/reset_map": Rpc(
        "map/srv/ResetMap.srv", lambda c, r: c.map_call("reset_map")),
}

# Server-streaming RPC: one HealthState frame per health_period_sec.
HEALTH_STREAM = "robonix/primitive/health/stream"
HEALTH_STREAM_IDL = "health/srv/StreamHealthState.srv"
# Velocity input topic.
TWIST_IN = "robonix/primitive/chassis/twist_in"


def _header(frame_id: str) -> dict:
    return {"header": {"frame_id": frame_id}}


def _odom_msg(core) -> Optional[dict]:
    o = core.odom()
    return None if o is None else {
        **_header(o["frame_id"]), "child_frame_id": o["child_frame_id"],
        "pose": {"pose": {"position": {"x": o["x"], "y": o["y"], "z": 0.0},
                          "orientation": _quat(o["yaw"])}},
        "twist": {"twist": {"linear": {"x": o["vx"], "y": o["vy"], "z": 0.0},
                            "angular": {"x": 0.0, "y": 0.0, "z": o["wz"]}}}}


def _scan_msg(core) -> Optional[dict]:
    s = core.scan()
    return None if s is None else {
        **_header(s["frame_id"]), **{k: v for k, v in s.items() if k != "frame_id"}}


def _imu_msg(core) -> Optional[dict]:
    m = core.imu()
    if m is None:
        return None
    vec = lambda v: {"x": v[0], "y": v[1], "z": v[2]}  # noqa: E731
    q = m["orientation"]
    return {**_header(m["frame_id"]),
            "orientation": {"x": q[0], "y": q[1], "z": q[2], "w": q[3]},
            "orientation_covariance": list(m["orientation_covariance"]),
            "angular_velocity": vec(m["angular_velocity"]),
            "linear_acceleration": vec(m["linear_acceleration"])}


def _grid_msg(core) -> Optional[dict]:
    g = core.grid()
    return None if g is None else {
        **_header(g["frame_id"]),
        "info": {"resolution": g["resolution"], "width": g["width"], "height": g["height"],
                 "origin": {"position": {"x": g["origin_x"], "y": g["origin_y"], "z": 0.0},
                            "orientation": _quat(0.0)}},
        "data": g["data"]}


def _pose_msg(core) -> Optional[dict]:
    p = core.map_pose()
    return None if p is None else {
        **_header(p["frame_id"]),
        "pose": {"pose": {"position": {"x": p["x"], "y": p["y"], "z": 0.0},
                          "orientation": _quat(p["theta"])}}}


TOPICS_OUT: Dict[str, TopicOut] = {
    "robonix/primitive/chassis/odom": TopicOut("nav_msgs/msg/Odometry", "odom", _odom_msg),
    "robonix/primitive/lidar/lidar": TopicOut(
        "sensor_msgs/msg/LaserScan", "scan", _scan_msg, "scan_period_sec"),
    "robonix/primitive/imu/imu": TopicOut("sensor_msgs/msg/Imu", "imu", _imu_msg),
    "robonix/service/map/occupancy_grid": TopicOut(
        "nav_msgs/msg/OccupancyGrid", "map", _grid_msg, "map_period_sec"),
    "robonix/service/map/pose": TopicOut(
        "geometry_msgs/msg/PoseWithCovarianceStamped", "map_pose", _pose_msg),
}


def all_contract_ids() -> set:
    return set(RPC) | set(TOPICS_OUT) | {HEALTH_STREAM, TWIST_IN}

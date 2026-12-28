"""Robonix binding: serves the contract layer through robonix-api.

robonix-api, rclpy, ROS message packages, and the generated contract stubs
are imported lazily, so the contract layer and its tests run without them.
Every rule lives in the contract layer; this module only converts messages.
"""

import json
import logging
import math
import threading
import time

from . import sensors
from .core import ChassisCore

log = logging.getLogger(__name__)

PROVIDER_ID = "slamware_sdk_chassis"
NAMESPACE = "robonix/primitive/chassis"
CHASSIS, NAV, MAP = "robonix/primitive/chassis", "robonix/service/navigation", "robonix/service/map"

# Topic contracts: contract id -> (topic config key, ROS type, rate config key, builder).
TOPICS = {
    f"{CHASSIS}/odom": ("odom_topic", "nav_msgs/Odometry", "odom_rate_hz", "odom"),
    "robonix/primitive/lidar/lidar": ("scan_topic", "sensor_msgs/LaserScan", "scan_rate_hz", "scan"),
    "robonix/primitive/imu/imu": ("imu_topic", "sensor_msgs/Imu", "imu_rate_hz", "imu"),
    f"{MAP}/pose": ("map_pose_topic", "geometry_msgs/PoseWithCovarianceStamped",
                    "map_pose_rate_hz", "map_pose"),
    f"{MAP}/occupancy_grid": ("grid_topic", "nav_msgs/OccupancyGrid", "grid_period_sec",
                              "occupancy_grid"),
}


class RealClock:
    now = staticmethod(time.monotonic)
    sleep = staticmethod(time.sleep)


def make_backend(cfg):
    if cfg["backend"] == "fake":
        from .fake import FakeChassis
        return FakeChassis(RealClock)
    from .sdk_backend import SdkBackend
    return SdkBackend()


def _yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))


def _quaternion(target, yaw):
    target.z, target.w = math.sin(yaw / 2), math.cos(yaw / 2)


# -- ROS message builders -------------------------------------------------

def _header(msg, frame_id, stamp):
    msg.header.frame_id, msg.header.stamp = frame_id, stamp


def build_odom(cls, d, stamp):
    msg = cls()
    _header(msg, d["frame_id"], stamp)
    msg.child_frame_id = d["child_frame_id"]
    msg.pose.pose.position.x, msg.pose.pose.position.y = d["x"], d["y"]
    _quaternion(msg.pose.pose.orientation, d["yaw"])
    msg.twist.twist.linear.x, msg.twist.twist.linear.y = d["vx"], d["vy"]
    msg.twist.twist.angular.z = d["wz"]
    return msg


def build_scan(cls, d, stamp):
    msg = cls()
    _header(msg, d["frame_id"], stamp)
    for key in ("angle_min", "angle_max", "angle_increment", "range_min", "range_max"):
        setattr(msg, key, float(d[key]))
    msg.ranges = [float(r) for r in d["ranges"]]
    return msg


def build_imu(cls, d, stamp):
    msg = cls()
    _header(msg, d["frame_id"], stamp)
    o = msg.orientation
    o.x, o.y, o.z, o.w = d["orientation"]
    msg.orientation_covariance = list(d["orientation_covariance"])
    v, a = msg.angular_velocity, msg.linear_acceleration
    v.x, v.y, v.z = d["angular_velocity"]
    a.x, a.y, a.z = d["linear_acceleration"]
    return msg


def build_map_pose(cls, d, stamp):
    msg = cls()
    _header(msg, d["frame_id"], stamp)
    msg.pose.pose.position.x, msg.pose.pose.position.y = d["x"], d["y"]
    _quaternion(msg.pose.pose.orientation, d["theta"])
    return msg


def build_occupancy_grid(cls, d, stamp):
    msg = cls()
    _header(msg, d["frame_id"], stamp)
    msg.info.resolution, msg.info.width, msg.info.height = d["resolution"], d["width"], d["height"]
    msg.info.origin.position.x, msg.info.origin.position.y = d["origin_x"], d["origin_y"]
    msg.info.origin.orientation.w = 1.0
    msg.data = list(d["data"])
    return msg


BUILDERS = {"odom": build_odom, "scan": build_scan, "imu": build_imu,
            "map_pose": build_map_pose, "occupancy_grid": build_occupancy_grid}


# -- RPC handlers: contract id -> fn(core, request) -> reply dict -----------

def _move(core, req):
    c = req.command
    reply = core.motion.move(**{f: getattr(c, f) for f in (
        "linear_x", "linear_y", "linear_z", "angular_x", "angular_y", "angular_z",
        "duration_sec", "forward_m", "rotate_deg")})
    return {"status": {"data": json.dumps(reply)}}


def _navigate(core, req):
    p = req.goal.pose
    return core.navigation.navigate(p.position.x, p.position.y, _yaw(p.orientation),
                                    req.goal.header.frame_id)


def _load_map(core, req):
    pose = (req.x, req.y, req.theta) if req.has_initial_pose else None
    return core.maps.load_map(req.map_id, req.mode, pose)


RPCS = {
    f"{CHASSIS}/move": _move,
    "robonix/primitive/health/state": lambda core, req: {"state": sensors.health_state(core)},
    f"{NAV}/navigate": _navigate,
    f"{NAV}/navigate/status": lambda core, req: core.navigation.status(req.run_id),
    f"{NAV}/navigate/cancel": lambda core, req: core.navigation.cancel(req.run_id),
    f"{NAV}/set_speed_limit": lambda core, req: core.navigation.set_speed_limit(
        req.percentage, req.run_id, req.persist),
    f"{NAV}/get_speed_limit": lambda core, req: core.navigation.get_speed_limit(),
    f"{NAV}/adjust_speed": lambda core, req: core.navigation.adjust_speed(
        req.direction, req.run_id, req.persist),
    f"{MAP}/save_map": lambda core, req: core.maps.save_map(req.map_id, req.note),
    f"{MAP}/load_map": _load_map,
    f"{MAP}/list_maps": lambda core, req: core.maps.list_maps(),
    f"{MAP}/delete_map": lambda core, req: core.maps.delete_map(req.map_id),
    f"{MAP}/switch_mode": lambda core, req: core.maps.switch_mode(req.mode),
    f"{MAP}/get_mode": lambda core, req: core.maps.get_mode(),
    f"{MAP}/get_pose": lambda core, req: core.maps.get_pose(),
    f"{MAP}/pose_estimate": lambda core, req: core.maps.pose_estimate(
        req.x, req.y, req.theta, req.cov_xy, req.cov_theta),
    f"{MAP}/reset_map": lambda core, req: core.maps.reset_map(),
}
STREAMS = {"robonix/primitive/health/stream"}
TWIST_IN = f"{CHASSIS}/twist_in"


def declared_contracts():
    """Every contract this binding serves (checked against the manifest)."""
    return sorted(set(TOPICS) | set(RPCS) | STREAMS | {TWIST_IN})


def _response_class(contract_id):
    """Generated reply message class for an rpc contract."""
    import robonix_contracts_pb2 as pb
    from google.protobuf import message_factory
    from robonix_api.lifecycle import contract_id_to_pascal
    service = pb.DESCRIPTOR.services_by_name[contract_id_to_pascal(contract_id)]
    return message_factory.GetMessageClass(service.methods[0].output_type)


def _grpc_handler(core, contract_id, fn):
    from google.protobuf import json_format
    cls = _response_class(contract_id)

    def handler(request):
        return json_format.ParseDict(fn(core, request), cls(), ignore_unknown_fields=True)
    return handler


def _health_stream(core):
    from google.protobuf import json_format
    cls = _response_class("robonix/primitive/health/stream")

    def handler(request, context):
        while context.is_active() and core.state != "terminated":
            yield json_format.ParseDict({"state": sensors.health_state(core)}, cls())
            time.sleep(core.cfg["health_period_sec"])
    return handler


class Runtime:
    """Owns the robonix-api provider, publishers, and the periodic thread."""

    def __init__(self, core=None):
        from robonix_api import Primitive
        self.core = core or ChassisCore(make_backend, RealClock)
        self.provider = Primitive(id=PROVIDER_ID, namespace=NAMESPACE)
        self._stop = threading.Event()
        self._thread = None
        self._wire()

    def _wire(self):
        from robonix_api import Err, Ok
        p, core = self.provider, self.core
        for contract_id, fn in RPCS.items():
            p.grpc(contract_id)(_grpc_handler(core, contract_id, fn))
        p.grpc("robonix/primitive/health/stream")(_health_stream(core))

        import chassis_mcp  # generated by rbnx codegen
        import std_msgs_mcp

        def move(request: chassis_mcp.ExecuteMoveCommand_Request) -> chassis_mcp.ExecuteMoveCommand_Response:
            """Bounded chassis motion: forward_m (m), rotate_deg (deg, CCW positive),
            or a velocity for duration_sec. All zeros stops the robot."""
            reply = _move(core, request)
            return chassis_mcp.ExecuteMoveCommand_Response(
                status=std_msgs_mcp.String(data=reply["status"]["data"]))
        p.mcp(f"{CHASSIS}/move")(move)

        @p.on_init
        def on_init(cfg):
            reply = core.init(cfg)
            if not reply["ok"]:
                return Err(reply["error"])
            self._declare_topics()
            return Ok()

        @p.on_activate
        def on_activate():
            reply = core.activate()
            if reply["ok"]:
                self._start_thread()
            return Ok() if reply["ok"] else Err(reply["error"])

        @p.on_deactivate
        def on_deactivate():
            reply = core.deactivate()
            return Ok() if reply["ok"] else Err(reply["error"])

        @p.on_shutdown
        def on_shutdown():
            self._stop.set()
            core.shutdown()
            return Ok()

    def _declare_topics(self):
        cfg, p = self.core.cfg, self.provider
        for contract_id, (topic_key, ros_type, _, _) in TOPICS.items():
            p.create_publisher(contract_id, topic=cfg[topic_key], msg_type=ros_type)
        p.create_subscription(
            TWIST_IN, topic=cfg["cmd_vel_topic"], msg_type="geometry_msgs/Twist",
            callback=lambda m: self.core.motion.twist(
                linear_x=m.linear.x, linear_y=m.linear.y, linear_z=m.linear.z,
                angular_x=m.angular.x, angular_y=m.angular.y, angular_z=m.angular.z))

    def _start_thread(self):
        if self._thread is None:
            self._thread = threading.Thread(target=self._loop, name="chassis-periodic", daemon=True)
            self._thread.start()

    def _loop(self):
        from robonix_api.ros import RosBackend, resolve_msg_type
        core, cfg = self.core, self.core.cfg
        due = {cid: 0.0 for cid in TOPICS}
        while not self._stop.is_set():
            core.tick()
            now = time.monotonic()
            for contract_id, (_, ros_type, rate_key, name) in TOPICS.items():
                if now < due[contract_id]:
                    continue
                interval = cfg[rate_key] if rate_key.endswith("_sec") else 1.0 / cfg[rate_key]
                due[contract_id] = now + interval
                data = getattr(sensors, name)(core)
                if data is None:
                    continue
                try:
                    stamp = RosBackend.get().node.get_clock().now().to_msg()
                    msg = BUILDERS[name](resolve_msg_type(ros_type), data, stamp)
                    self.provider.emit(contract_id, msg)
                except Exception:  # noqa: BLE001
                    log.exception("publishing %s failed", contract_id)
            self._stop.wait(cfg["control_period_sec"])

    def run(self):
        self.provider.run()

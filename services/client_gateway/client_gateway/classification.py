"""Capability classification shared by runtime discovery and offline reports."""

MOVE_IDS = {"robonix/primitive/chassis/move", "robonix/primitive/quadruped/move"}
TWIST_IDS = {"robonix/primitive/chassis/twist_in", "robonix/primitive/quadruped/twist_in"}
SNAPSHOT_IDS = {
    "robonix/primitive/camera/snapshot",
    "robonix/primitive/camera/depth_snapshot",
    "robonix/primitive/lidar/snapshot",
}
READ_QUERY_IDS = SNAPSHOT_IDS | {
    "robonix/system/scene/list_objects",
    "robonix/system/scene/list_regions",
    "robonix/service/map/get_mode",
    "robonix/primitive/gripper/info",
    "robonix/primitive/hand/info",
}


OUTPUT_KINDS = {
    "sensor_msgs/msg/Image": "rgb",
    "sensor_msgs/msg/CompressedImage": "rgb",
    "nav_msgs/msg/Odometry": "odometry",
    "sensor_msgs/msg/PointCloud2": "pointcloud",
    "sensor_msgs/msg/LaserScan": "scan2d",
    "nav_msgs/msg/OccupancyGrid": "occupancy_grid",
    "sensor_msgs/msg/JointState": "joints",
    "sensor_msgs/msg/Imu": "imu",
    "geometry_msgs/msg/Pose": "pose",
    "geometry_msgs/msg/PoseStamped": "pose",
    "geometry_msgs/msg/PoseWithCovarianceStamped": "pose",
}
TRANSPORT_PRIORITY = {"ros2": 0, "grpc": 1, "mcp": 2}
# The closed transport/mode matrix: it decides how a capability is consumed.
# A missing cell is reported as unsupported instead of being dropped silently.
ACCESS = {
    ("ros2", "rpc"): "call",
    ("ros2", "topic_in"): "publish",
    ("ros2", "topic_out"): "subscribe",
    ("grpc", "rpc"): "call",
    ("grpc", "topic_in"): "stream_in",
    ("grpc", "topic_out"): "stream_out",
    ("grpc", "rpc_server_stream"): "server_stream",
    ("grpc", "rpc_client_stream"): "client_stream",
    ("grpc", "rpc_bidirectional_stream"): "bidirectional",
    ("mcp", "rpc"): "call",
}


def output_kind(contract_id: str, message: str) -> str:
    """Resolve the render kind from the contract, not only the ROS message type.

    ``camera/rgb`` and ``camera/depth`` both publish ``sensor_msgs/msg/Image``;
    the contract name is the only place that distinguishes them.
    """
    if (message == "sensor_msgs/msg/Image"
            and contract_id.rsplit("/", 1)[-1].startswith("depth")):
        return "depth"
    return OUTPUT_KINDS.get(message, "fields")


def classify(contract_id: str, mode: str, message: str, transport: str,
             read_only_contracts=()) -> tuple[str, str, str]:
    """Resolve how to consume a capability and which form it has.

    ``(transport, mode)`` decides the access path; the contract's IDL and
    semantics only decide the render kind. Unsupported cells stay visible as
    ``unsupported`` with a reason rather than disappearing from the catalog.
    """
    access = ACCESS.get((transport, mode))
    if access is None:
        return "unsupported", "unsupported", (
            f"{transport.upper()} does not support {mode or 'a missing'} mode")
    if access in {"subscribe", "stream_out"}:
        return access, output_kind(contract_id, message), ""
    if access == "publish":
        if contract_id in TWIST_IDS and message == "geometry_msgs/msg/Twist":
            return access, "twist", ""
        return "unsupported", "unsupported", "Generic input publishing is not supported"
    if access == "call":
        if transport == "grpc" and contract_id in MOVE_IDS:
            return access, "move", ""
        if contract_id in READ_QUERY_IDS or contract_id in read_only_contracts:
            return access, "query", ""
        return "unsupported", "unsupported", "RPC is not configured as read-only"
    if access == "server_stream":
        if contract_id in read_only_contracts:
            return access, "stream", ""
        return "unsupported", "unsupported", "Stream is not configured as read-only"
    if access == "stream_in":
        return "unsupported", "unsupported", "Generic input publishing is not supported"
    return access, "unsupported", f"{mode} upstream is not implemented"

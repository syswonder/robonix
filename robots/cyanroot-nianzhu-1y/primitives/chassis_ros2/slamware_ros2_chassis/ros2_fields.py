"""Read only the fields ros2_backend.py uses from high-rate vendor messages.

Plain attribute access instead of a generic reflective conversion; each
function returns the same dict shape a full conversion would, limited to
the keys the backend reads. Message types without an entry here are
converted generically by the transport.
"""
from __future__ import annotations


def _xyz(v) -> dict:
    return {"x": v.x, "y": v.y, "z": v.z}


def _quat(q) -> dict:
    return {"x": q.x, "y": q.y, "z": q.z, "w": q.w}


def _pose(p) -> dict:
    return {"position": _xyz(p.position), "orientation": _quat(p.orientation)}


def odometry(m) -> dict:
    twist = m.twist.twist
    return {"pose": {"pose": _pose(m.pose.pose)},
            "twist": {"twist": {"linear": _xyz(twist.linear), "angular": _xyz(twist.angular)}}}


def pose_stamped(m) -> dict:
    return {"pose": _pose(m.pose)}


def imu(m) -> dict:
    return {"orientation": _quat(m.orientation),
            "orientation_covariance": list(m.orientation_covariance),
            "angular_velocity": _xyz(m.angular_velocity),
            "linear_acceleration": _xyz(m.linear_acceleration)}


def laser_scan(m) -> dict:
    return {"angle_min": m.angle_min, "angle_increment": m.angle_increment,
            "range_min": m.range_min, "range_max": m.range_max, "ranges": list(m.ranges)}


def string(m) -> dict:
    return {"data": m.data}


BY_TYPE = {
    "nav_msgs/msg/Odometry": odometry,
    "geometry_msgs/msg/PoseStamped": pose_stamped,
    "sensor_msgs/msg/Imu": imu,
    "sensor_msgs/msg/LaserScan": laser_scan,
    "std_msgs/msg/String": string,
}

"""Field extraction gives the shapes ros2_backend.py reads (no ROS needed)."""
import math
from types import SimpleNamespace as N

from slamware_ros2_chassis import ros2_fields
from slamware_ros2_chassis.config import Config
from slamware_ros2_chassis.ros2_backend import TOPICS_IN, Ros2Backend


def xyz(x=0.0, y=0.0, z=0.0):
    return N(x=x, y=y, z=z)


def quat(yaw):
    return N(x=0.0, y=0.0, z=math.sin(yaw / 2), w=math.cos(yaw / 2))


class Transport:
    def __init__(self):
        self.subs = {}

    def subscribe(self, topic, msg_type, callback):
        self.subs[topic] = (msg_type, callback)

    def deliver(self, suffix, msg):
        msg_type, callback = self.subs[f"/slamware_ros_sdk_server_node/{suffix}"]
        callback(ros2_fields.BY_TYPE[msg_type](msg))


def test_every_high_rate_vendor_topic_has_an_extractor():
    used = {msg_type for _, msg_type in TOPICS_IN.values()}
    assert {"nav_msgs/msg/Odometry", "geometry_msgs/msg/PoseStamped", "sensor_msgs/msg/Imu",
            "sensor_msgs/msg/LaserScan", "std_msgs/msg/String"} <= used


def test_backend_reads_extracted_messages():
    transport = Transport()
    backend = Ros2Backend(Config({"backend": "ros2"}), transport, N(now=lambda: 0.0))
    pose = N(position=xyz(1.0, 2.0), orientation=quat(0.5))
    transport.deliver("state", N(data="connected"))
    transport.deliver("odom", N(pose=N(pose=pose),
                                twist=N(twist=N(linear=xyz(0.1), angular=xyz(z=0.2)))))
    transport.deliver("robot_pose", N(pose=pose))
    transport.deliver("imu_raw_data", N(orientation=N(x=0.0, y=0.0, z=0.0, w=0.0),
                                        orientation_covariance=[0.0] * 9,
                                        angular_velocity=xyz(z=0.3),
                                        linear_acceleration=xyz(z=9.8)))
    transport.deliver("scan", N(angle_min=-1.0, angle_increment=0.5, range_min=0.1,
                                range_max=10.0, ranges=[1.0, math.inf]))
    odom = backend.odom()
    assert (odom.pose.x, odom.pose.y, odom.vx, odom.wz) == (1.0, 2.0, 0.1, 0.2)
    assert math.isclose(backend.map_pose().yaw, 0.5)
    assert backend.imu().orientation is None
    assert [p[2] for p in backend.scan_points()] == [True, False]

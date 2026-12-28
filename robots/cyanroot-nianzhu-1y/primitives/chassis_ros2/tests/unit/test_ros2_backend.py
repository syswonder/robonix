"""The vendor ROS 2 node backend, driven through an in-memory transport."""
import math

import pytest

from slamware_ros2_chassis.backend import BackendError, NavState, Pose2D
from slamware_ros2_chassis.config import Config
from slamware_ros2_chassis.ros2_backend import Ros2Backend

NODE = "/slamware_ros_sdk_server_node"


class Clock:
    def __init__(self):
        self.t = 0.0

    def now(self):
        return self.t


class Transport:
    def __init__(self):
        self.subs, self.sent, self.calls, self.replies = {}, [], [], {}

    def subscribe(self, topic, msg_type, callback):
        self.subs[topic] = callback

    def publish(self, topic, msg_type, fields):
        self.sent.append((topic, fields))

    def call(self, service, srv_type, fields, timeout):
        self.calls.append((service, fields))
        return self.replies.get(service, {})

    def feed(self, suffix, fields):
        self.subs[f"{NODE}/{suffix}"](fields)

    def topics(self):
        return [topic for topic, _ in self.sent]


def quat(yaw):
    return {"x": 0.0, "y": 0.0, "z": math.sin(yaw / 2), "w": math.cos(yaw / 2)}


def odom(x=0.0, y=0.0, yaw=0.0, vx=0.0, wz=0.0):
    return {"pose": {"pose": {"position": {"x": x, "y": y, "z": 0.0}, "orientation": quat(yaw)}},
            "twist": {"twist": {"linear": {"x": vx, "y": 0.0, "z": 0.0},
                                "angular": {"x": 0.0, "y": 0.0, "z": wz}}}}


def pose(x, y, yaw):
    return {"pose": {"position": {"x": x, "y": y, "z": 0.0}, "orientation": quat(yaw)}}


@pytest.fixture
def rig():
    clock, transport = Clock(), Transport()
    backend = Ros2Backend(Config({"backend": "ros2", "nav_max_linear_mps": 0.5}),
                          transport, clock)
    transport.feed("state", {"data": "connected"})
    transport.feed("odom", odom())
    transport.feed("robot_pose", pose(0.0, 0.0, 0.0))
    return backend, transport, clock


def test_connection_follows_fresh_vendor_messages(rig):
    backend, transport, clock = rig
    assert backend.connected()
    clock.t = 1.5
    assert not backend.connected()
    with pytest.raises(BackendError):
        backend.send_velocity(0.1, 0.0, 0.0)
    transport.feed("odom", odom())
    assert backend.connected()


def test_odom_pose_and_velocity(rig):
    backend, transport, _ = rig
    transport.feed("odom", odom(1.0, 2.0, 0.5, vx=0.1, wz=0.2))
    sample = backend.odom()
    assert (sample.pose.x, sample.pose.y) == (1.0, 2.0)
    assert math.isclose(sample.pose.yaw, 0.5) and sample.vx == 0.1 and sample.wz == 0.2


def test_stop_sends_zero_velocity_then_cancel(rig):
    backend, transport, _ = rig
    backend.send_velocity(0.1, 0.0, 0.2)
    backend.stop()
    (t1, twist), (t2, _) = transport.sent[-2:]
    assert t1 == "/cmd_vel" and twist["linear"]["x"] == 0.0 and twist["angular"]["z"] == 0.0
    assert t2 == f"{NODE}/cancel_action"


def test_scan_points_mark_invalid_returns(rig):
    backend, transport, _ = rig
    transport.feed("scan", {"angle_min": -1.0, "angle_increment": 0.5, "range_min": 0.1,
                            "range_max": 10.0, "ranges": [1.0, math.inf, 0.05, 20.0, 2.0]})
    points = backend.scan_points()
    assert [p[2] for p in points] == [True, False, False, False, True]
    assert points[4][0] == 1.0


def test_imu_without_orientation(rig):
    backend, transport, _ = rig
    transport.feed("imu_raw_data", {"orientation": {"x": 0.0, "y": 0.0, "z": 0.0, "w": 0.0},
                                    "orientation_covariance": [0.0] * 9,
                                    "angular_velocity": {"x": 0.0, "y": 0.0, "z": 0.3},
                                    "linear_acceleration": {"x": 0.0, "y": 0.0, "z": 9.8}})
    sample = backend.imu()
    assert sample.orientation is None and sample.angular_velocity[2] == 0.3


def test_health_from_basic_state(rig):
    backend, transport, _ = rig
    transport.feed("robot_basic_state", {"battery_percentage": 64, "is_charging": True,
                                         "is_map_building_enabled": False})
    health = backend.health()
    assert health.battery_percent == 64.0 and health.charging and health.estop is None


def test_no_ceiling_reported_and_goal_speed_ratio(rig):
    backend, transport, _ = rig
    assert backend.nav_max_mps() is None
    backend.move_to(Pose2D(1.0, 2.0, 0.5), 0.25)
    topic, goal = transport.sent[-1]
    assert topic == f"{NODE}/move_to"
    assert goal["location"]["x"] == 1.0 and goal["yaw"] == 0.5
    assert goal["options"]["speed_ratio"] == {"is_valid": True, "value": 0.5}
    backend.set_nav_speed(0.1)
    assert transport.sent[-1][1]["options"]["speed_ratio"]["value"] == pytest.approx(0.2)


def test_run_succeeds_after_settling_at_goal(rig):
    backend, transport, clock = rig
    backend.move_to(Pose2D(1.0, 0.0, 0.0), 0.25)
    transport.feed("odom", odom(vx=0.2))
    assert backend.nav_state() == NavState.RUNNING
    clock.t = 0.5
    transport.feed("state", {"data": "connected"})
    transport.feed("odom", odom())
    transport.feed("robot_pose", pose(0.95, 0.02, 0.05))
    assert backend.nav_state() == NavState.RUNNING
    clock.t = 1.6
    transport.feed("odom", odom())
    assert backend.nav_state() == NavState.SUCCEEDED


def test_run_fails_and_is_cancelled_after_stall(rig):
    backend, transport, clock = rig
    backend.move_to(Pose2D(3.0, 0.0, 0.0), 0.25)
    for t in range(1, 17):
        clock.t = float(t)
        transport.feed("odom", odom())
        state = backend.nav_state()
    assert state == NavState.FAILED
    assert transport.topics()[-1] == f"{NODE}/cancel_action"


def test_map_blob_round_trip_through_vendor_services(rig):
    backend, transport, _ = rig
    transport.replies["/sync_get_stcm"] = {"raw_stcm": [1, 2, 3]}
    assert backend.get_map_bytes() == b"\x01\x02\x03"
    backend.set_map_bytes(b"\x01\x02\x03", Pose2D(1.0, 0.0, 0.0))
    service, fields = transport.calls[-1]
    assert service == "/sync_set_stcm" and fields["raw_stcm"] == [1, 2, 3]
    assert fields["robot_pose"]["position"]["x"] == 1.0


def test_mode_reads_request_until_device_reports(rig):
    backend, transport, clock = rig
    with pytest.raises(BackendError):
        backend.mapping_enabled()
    backend.set_mapping(True)
    assert backend.mapping_enabled() is True
    assert transport.sent[-1][1] == {"kind": {"kind": 0}, "enabled": True}
    clock.t = 0.5
    transport.feed("robot_basic_state", {"is_map_building_enabled": False})
    assert backend.mapping_enabled() is False

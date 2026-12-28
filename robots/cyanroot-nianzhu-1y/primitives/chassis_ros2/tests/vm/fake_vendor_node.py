#!/usr/bin/env python3
"""Fake vendor ROS 2 node for stack tests without a device.

Publishes the vendor node's topics with its default names and message types
and accepts its commands and map services, so the "ros2" backend can be run
end to end. Needs ROS 2 and the vendor's slamware_ros_sdk interfaces built.
Run: python3 tests/vm/fake_vendor_node.py
"""
import math

import rclpy
from geometry_msgs.msg import Pose, PoseStamped, Twist
from nav_msgs.msg import Odometry, OccupancyGrid
from rclpy.node import Node
from sensor_msgs.msg import Imu, LaserScan
from slamware_ros_sdk.msg import (CancelActionRequest, ClearMapRequest, MoveToRequest,
                                  RobotBasicState, SetMapUpdateRequest)
from slamware_ros_sdk.srv import SyncGetStcm, SyncSetStcm
from std_msgs.msg import String

NS = "/slamware_ros_sdk_server_node"
NAV_MAX_MPS = 0.5
CMD_TIMEOUT_S = 0.5
GRID = 20


def quat(msg, yaw):
    msg.z, msg.w = math.sin(yaw / 2), math.cos(yaw / 2)


class FakeVendorNode(Node):
    def __init__(self):
        super().__init__("fake_slamware_vendor_node")
        self.x = self.y = self.yaw = 0.0
        self.cmd, self.cmd_time = (0.0, 0.0), -1.0
        self.goal, self.speed = None, 0.0
        self.mapping = False
        self.cells = [0] * GRID + [100] * GRID + [-1] * (GRID * (GRID - 2))
        pub = self.create_publisher
        self.p_odom = pub(Odometry, f"{NS}/odom", 10)
        self.p_pose = pub(PoseStamped, f"{NS}/robot_pose", 10)
        self.p_scan = pub(LaserScan, f"{NS}/scan", 10)
        self.p_imu = pub(Imu, f"{NS}/imu_raw_data", 10)
        self.p_map = pub(OccupancyGrid, f"{NS}/map", 1)
        self.p_basic = pub(RobotBasicState, f"{NS}/robot_basic_state", 1)
        self.p_state = pub(String, f"{NS}/state", 1)
        sub = self.create_subscription
        sub(Twist, "/cmd_vel", self.on_cmd, 10)
        sub(MoveToRequest, f"{NS}/move_to", self.on_move_to, 1)
        sub(CancelActionRequest, f"{NS}/cancel_action", self.on_cancel, 1)
        sub(Pose, f"{NS}/set_pose", self.on_set_pose, 1)
        sub(ClearMapRequest, f"{NS}/clear_map", self.on_clear, 1)
        sub(SetMapUpdateRequest, f"{NS}/set_map_update", self.on_map_update, 1)
        self.create_service(SyncGetStcm, "/sync_get_stcm", self.on_get_map)
        self.create_service(SyncSetStcm, "/sync_set_stcm", self.on_set_map)
        self.create_timer(0.05, self.fast)
        self.create_timer(0.1, self.publish_scan)
        self.create_timer(1.0, self.slow)

    def now(self):
        return self.get_clock().now().nanoseconds / 1e9

    def on_cmd(self, msg):
        self.cmd, self.cmd_time, self.goal = (msg.linear.x, msg.angular.z), self.now(), None

    def on_move_to(self, msg):
        ratio = msg.options.speed_ratio.value if msg.options.speed_ratio.is_valid else 1.0
        self.goal, self.speed = (msg.location.x, msg.location.y, msg.yaw), ratio * NAV_MAX_MPS

    def on_cancel(self, _msg):
        self.goal, self.cmd = None, (0.0, 0.0)

    def on_set_pose(self, msg):
        self.x, self.y = msg.position.x, msg.position.y
        self.yaw = 2 * math.atan2(msg.orientation.z, msg.orientation.w)

    def on_clear(self, _msg):
        self.cells = [-1] * (GRID * GRID)

    def on_map_update(self, msg):
        self.mapping = msg.enabled

    def on_get_map(self, _request, response):
        response.raw_stcm = bytes([v % 256 for v in self.cells])
        return response

    def on_set_map(self, request, response):
        self.on_set_pose(request.robot_pose)
        return response

    def fast(self):
        dt = 0.05
        vx, wz = self.cmd if self.now() - self.cmd_time <= CMD_TIMEOUT_S else (0.0, 0.0)
        if self.goal is not None:
            gx, gy, gyaw = self.goal
            dist = math.hypot(gx - self.x, gy - self.y)
            if dist > 0.02:
                self.yaw = math.atan2(gy - self.y, gx - self.x)
                vx, wz = min(self.speed, dist / dt), 0.0
            else:
                self.yaw, self.goal, vx, wz = gyaw, None, 0.0, 0.0
        self.yaw += wz * dt
        self.x += vx * math.cos(self.yaw) * dt
        self.y += vx * math.sin(self.yaw) * dt
        stamp = self.get_clock().now().to_msg()
        odom = Odometry()
        odom.header.stamp, odom.header.frame_id, odom.child_frame_id = stamp, "odom", "base_link"
        odom.pose.pose.position.x, odom.pose.pose.position.y = self.x, self.y
        quat(odom.pose.pose.orientation, self.yaw)
        odom.twist.twist.linear.x, odom.twist.twist.angular.z = vx, wz
        self.p_odom.publish(odom)
        pose = PoseStamped()
        pose.header.stamp, pose.header.frame_id = stamp, "robot_pose"
        pose.pose = odom.pose.pose
        self.p_pose.publish(pose)
        imu = Imu()
        imu.header.stamp, imu.header.frame_id = stamp, "imu_link"
        imu.angular_velocity.z, imu.linear_acceleration.z = wz, 9.81
        self.p_imu.publish(imu)

    def publish_scan(self):
        scan = LaserScan()
        scan.header.stamp, scan.header.frame_id = self.get_clock().now().to_msg(), "laser"
        scan.angle_min, scan.angle_increment = -math.pi, math.radians(1.0)
        scan.angle_max = scan.angle_min + 359 * scan.angle_increment
        scan.range_min, scan.range_max = 0.05, 25.0
        scan.ranges = [2.0] * 360
        self.p_scan.publish(scan)

    def slow(self):
        self.p_state.publish(String(data="connected"))
        basic = RobotBasicState()
        basic.battery_percentage, basic.is_map_building_enabled = 80, self.mapping
        basic.is_localization_enabled = True
        self.p_basic.publish(basic)
        grid = OccupancyGrid()
        grid.header.stamp, grid.header.frame_id = self.get_clock().now().to_msg(), "map"
        grid.info.resolution, grid.info.width, grid.info.height = 0.1, GRID, GRID
        grid.info.origin.position.x = grid.info.origin.position.y = -1.0
        grid.data = self.cells
        self.p_map.publish(grid)


def main():
    rclpy.init()
    node = FakeVendorNode()
    try:
        rclpy.spin(node)
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

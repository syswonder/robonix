"""Synthetic observations for the loopback-only room test. No hardware or command publisher."""

import math
import os
import socket
import time
from pathlib import Path


def require_isolation():
    if (
        [name for _, name in socket.if_nameindex()] != ["lo"]
        or os.environ.get("GO2_ALLOW_MOTION") != "0"
        or os.environ.get("ROS_LOCALHOST_ONLY") != "1"
        or os.environ.get("ROS_DOMAIN_ID") != "147"
    ):
        raise RuntimeError("Run the simulation via ./go2 demo inside its isolated namespace")


def main():
    require_isolation()
    import numpy as np
    import rclpy
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry
    from sensor_msgs.msg import PointCloud2, PointField
    from unitree_go.msg import SportModeState

    # Asymmetric indoor outline, a partition, a column and low cabinets.
    obstacles = [
        (-2.1, -2.0, -2.0, 6.0),
        (7.0, 7.1, -2.0, 6.0),
        (-2.0, 7.0, -2.1, -2.0),
        (-2.0, 7.0, 6.0, 6.1),
        (-2.0, 0.85, 1.4, 1.58),
        (4.85, 5.35, 1.6, 2.05),
        (-1.45, -0.6, -2.0, -0.95),
        (5.5, 7.0, 3.65, 4.55),
        (1.1, 2.0, 5.3, 6.0),
        (6.0, 7.0, -2.0, -0.85),
    ]
    rays = np.arange(720) * math.pi / 360
    dx, dy = np.cos(rays), np.sin(rays)
    rclpy.init()
    node = rclpy.create_node("indoor_synthetic_sensors")
    cloud = node.create_publisher(PointCloud2, "/scanner/cloud", 5)
    state = node.create_publisher(
        SportModeState, "/robonix/time_corrected/motion/sportmodestate", 10
    )
    odom = node.create_publisher(Odometry, "/robonix/time_corrected/raw/utlidar/robot_odom", 10)
    msg = SportModeState()
    msg.error_code = 2010
    pose = Odometry()
    pose.header.frame_id = "odom"
    pose.child_frame_id = "base_link"
    data = PointCloud2()
    data.header.frame_id = "base_link"
    data.height = 1
    data.width = len(rays)
    data.fields = [
        PointField(name=c, offset=4 * i, datatype=PointField.FLOAT32, count=1)
        for i, c in enumerate("xyz")
    ]
    data.is_dense = True
    data.point_step = 12
    data.row_step = 12 * len(rays)

    def ranges(x, y, yaw):
        vx, vy = np.cos(rays + yaw), np.sin(rays + yaw)
        vx[np.abs(vx) < 1e-9] = 1e-9
        vy[np.abs(vy) < 1e-9] = 1e-9
        distance = np.full(len(rays), 12.0)
        for left, right, bottom, top in obstacles:
            a, b = (left - x) / vx, (right - x) / vx
            c, d = (bottom - y) / vy, (top - y) / vy
            entry = np.maximum(np.minimum(a, b), np.minimum(c, d))
            exit_t = np.minimum(np.maximum(a, b), np.maximum(c, d))
            distance = np.minimum(distance, np.where((entry > 0) & (entry <= exit_t), entry, 12.0))
        return (
            np.column_stack((distance * dx, distance * dy, np.zeros_like(rays)))
            .astype("<f4")
            .tobytes()
        )

    x = y = yaw = linear = angular = last = 0.0

    def on_velocity(command):
        nonlocal linear, angular, last
        linear = command.linear.x
        angular = command.angular.z
        last = time.monotonic()

    node.create_subscription(Twist, "/go2/staged_nav2/cmd_vel", on_velocity, 10)
    session = Path.cwd().name
    surveying = session in {"mapping", "continue", "rebuild"}
    cabinet = (1.9, 2.25, 1.8, 2.6)
    if Path("cabinet").exists():
        obstacles.append(cabinet)
    clock = prev = time.monotonic()
    next_cloud = 0.0
    try:
        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.002)
            now = time.monotonic()
            dt = min(now - prev, 0.05)
            prev = now
            if surveying:
                started = Path("survey").exists()
                if not started:
                    clock = now
                elapsed = now - clock
                linear = angular = 0.0
                if started and elapsed < 14:
                    linear = 0.24
                elif started and elapsed < 19:
                    angular = math.pi / 10
                elif started and session in {"continue", "rebuild"} and elapsed < 28:
                    # Walk beyond the original corner on the continuation.
                    linear = 0.24
                elif started and not Path("surveyed").exists():
                    Path("surveyed").touch()
            elif now - last > 0.2:
                linear = angular = 0.0
            yaw += angular * dt
            vx, vy = linear * math.cos(yaw), linear * math.sin(yaw)
            x += vx * dt
            y += vy * dt
            stamp = node.get_clock().now().to_msg()
            msg.stamp.sec = stamp.sec
            msg.stamp.nanosec = stamp.nanosec
            msg.position[:2] = [x, y]
            msg.velocity[:2] = [vx, vy]
            msg.yaw_speed = angular
            msg.imu_state.rpy[:] = [0.0, 0.0, yaw]
            msg.imu_state.quaternion[:] = [math.cos(yaw / 2), 0.0, 0.0, math.sin(yaw / 2)]
            msg.imu_state.gyroscope[:] = [0.0, 0.0, angular]
            state.publish(msg)
            pose.header.stamp = stamp
            p = pose.pose.pose
            p.position.x, p.position.y = x, y
            p.orientation.z, p.orientation.w = math.sin(yaw / 2), math.cos(yaw / 2)
            t = pose.twist.twist
            t.linear.x, t.linear.y, t.angular.z = vx, vy, angular
            odom.publish(pose)
            if now >= next_cloud:
                if session == "rebuild" and Path("cabinet").exists() and cabinet not in obstacles:
                    obstacles.append(cabinet)
                data.header.stamp = stamp
                data.data = ranges(x, y, yaw)
                cloud.publish(data)
                next_cloud = now + 1 / 6
            time.sleep(max(0.0, 0.0125 - (time.monotonic() - now)))
    except KeyboardInterrupt:
        pass
    finally:
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

"""Align observed sparse laser returns in odometry for a private SLAM input."""

import math
from collections import deque

import numpy as np


class MappingScanHistory:
    """Fill empty angular bins from observed endpoints, aligned to the current odometry pose."""

    def __init__(self, seconds):
        if not math.isfinite(seconds) or seconds <= 0:
            raise ValueError("The scan history interval must be finite and positive")
        self.window_ns = round(seconds * 1e9)
        self.history = deque()

    def clear(self):
        self.history.clear()

    def update(self, stamp_ns, pose, scan):
        ranges = np.asarray(scan.ranges, dtype=np.float32)
        increment = scan.angle_increment
        if not len(ranges) or not math.isfinite(increment) or increment == 0:
            self.clear()
            return ranges.copy()
        valid = np.isfinite(ranges) & (ranges >= scan.range_min) & (ranges < scan.range_max)
        k = np.flatnonzero(valid)
        angle = scan.angle_min + k * scan.angle_increment + pose[2]
        world = np.column_stack(
            (pose[0] + ranges[k] * np.cos(angle), pose[1] + ranges[k] * np.sin(angle))
        )
        if self.history and stamp_ns <= self.history[-1][0]:
            self.history.clear()
        while self.history and stamp_ns - self.history[0][0] > self.window_ns:
            self.history.popleft()
        result = ranges.copy()
        if self.history:
            previous = np.concatenate([p for _, p in self.history])
            dx, dy = previous[:, 0] - pose[0], previous[:, 1] - pose[1]
            azimuth = np.arctan2(dy, dx) - pose[2]
            delta = np.mod((azimuth - scan.angle_min) * np.sign(increment), 2 * math.pi)
            distance = np.hypot(dx, dy)
            index = np.rint(delta / abs(increment)).astype(int)
            # Some full-circle projectors omit the duplicate last ray.
            if abs(len(ranges) * abs(increment) - 2 * math.pi) < 0.5 * abs(increment):
                index %= len(ranges)
            keep = (
                (index >= 0)
                & (index < len(ranges))
                & (distance >= scan.range_min)
                & (distance < scan.range_max)
            )
            fill = np.full(len(ranges), np.inf, dtype=np.float32)
            np.minimum.at(fill, index[keep], distance[keep])
            # A finite current measurement wins. Never add a filled bin back into history.
            missing = ~np.isfinite(ranges) & np.isfinite(fill)
            result[missing] = fill[missing]
        self.history.append((stamp_ns, world))
        return result


def main():
    from array import array

    import rclpy
    from rclpy.duration import Duration
    from rclpy.executors import ExternalShutdownException, MultiThreadedExecutor
    from rclpy.node import Node
    from rclpy.qos import qos_profile_sensor_data
    from rclpy.time import Time
    from sensor_msgs.msg import LaserScan
    from tf2_ros import Buffer, TransformException, TransformListener

    class MappingInput(Node):
        def __init__(self):
            super().__init__("mapping_scan_history")
            self.odom = self.declare_parameter("odom_frame", "odom").value
            self.samples = MappingScanHistory(self.declare_parameter("seconds", 0.5).value)
            self.tf_buffer = Buffer()
            self.listener = TransformListener(self.tf_buffer, self)
            # The native mapper can subscribe reliably as well as best-effort.
            self.output = self.create_publisher(LaserScan, "mapping_scan", 10)
            self.create_subscription(LaserScan, "scan", self.on_scan, qos_profile_sensor_data)

        def on_scan(self, scan):
            stamp = Time.from_msg(scan.header.stamp)
            try:
                tf = self.tf_buffer.lookup_transform(
                    self.odom, scan.header.frame_id, stamp, timeout=Duration(seconds=0.1)
                ).transform
            except TransformException:
                self.samples.clear()
            else:
                q = tf.rotation
                yaw = math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y * q.y + q.z * q.z))
                pose = (tf.translation.x, tf.translation.y, yaw)
                scan.ranges = array("f", self.samples.update(stamp.nanoseconds, pose, scan))
            self.output.publish(scan)

    rclpy.init()
    node = MappingInput()
    # TF subscriptions have their own callback group while a scan waits for its timestamp.
    executor = MultiThreadedExecutor(num_threads=2)
    executor.add_node(node)
    try:
        executor.spin()
    except (KeyboardInterrupt, ExternalShutdownException):
        pass
    finally:
        executor.shutdown()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

# SPDX-License-Identifier: MulanPSL-2.0
"""Publish Lite3 motion-host feedback on ROS 2."""

import math
import time

from .protocol import State


def _orientation(q, roll, pitch, yaw):
    r, p, y = (math.radians(v) / 2 for v in (roll, pitch, yaw))
    cr, cp, cy = math.cos(r), math.cos(p), math.cos(y)
    sr, sp, sy = math.sin(r), math.sin(p), math.sin(y)
    q.x = sr * cp * cy - cr * sp * sy
    q.y = cr * sp * cy + sr * cp * sy
    q.z = cr * cp * sy - sr * sp * cy
    q.w = cr * cp * cy + sr * sp * sy


class Feedback:
    def __init__(self, ros, resources, config, on_status, on_odom):
        from geometry_msgs.msg import PoseWithCovarianceStamped, Twist
        from nav_msgs.msg import Odometry
        from sensor_msgs.msg import Imu, JointState
        from std_msgs.msg import Float64
        from tf2_msgs.msg import TFMessage

        def publisher(cls, topic, qos="reliable"):
            pub = ros.create_publisher(cls, topic, qos=qos)
            resources.callback(ros.node.destroy_publisher, pub)
            return pub

        self.clock = ros.node.get_clock()
        self.on_status = on_status
        self.on_odom = on_odom
        self.parent = config.raw.get("odom_frame", "odom")
        self.child = config.raw.get("base_frame", "base_link")
        self.period = (
            1 / config.raw["odom_rate_hz"] if "odom_rate_hz" in config.raw else 0
        )
        self.last = -math.inf
        self.odom = publisher(Odometry, config.odom_topic)
        self.leg = publisher(PoseWithCovarianceStamped, "/leg_odom")
        self.tf = (
            publisher(TFMessage, "/tf")
            if config.raw.get("publish_odom_tf", True)
            else None
        )
        self.distance = publisher(Float64, "/us_publisher/ultrasound_distance")
        self.imu = publisher(Imu, "/imu/data")
        self.joints = publisher(JointState, "/joint_states")
        self.handle = publisher(Twist, "/handle_state", "best_effort")

    def publish(self, frame):
        from geometry_msgs.msg import Twist
        from sensor_msgs.msg import Imu, JointState

        stamp = self.clock.now().to_msg()
        if isinstance(frame, State):
            self.on_status(frame)
            self._pose(frame, stamp)
            return
        code, values = frame
        if code == 2306:
            msg = JointState()
            msg.header.stamp = stamp
            msg.name = [
                leg + "_Joint" + suffix
                for leg in ("LF", "RF", "LB", "RB")
                for suffix in ("", "_1", "_2")
            ]
            msg.position = [-v for v in values]
            self.joints.publish(msg)
        elif code == 2309:
            msg = Twist()
            msg.linear.x, msg.linear.y, msg.angular.z = values[0], values[1], -values[2]
            self.handle.publish(msg)
        elif code == 0x010901:
            msg = Imu()
            msg.header.stamp = stamp
            msg.header.frame_id = self.child
            _orientation(msg.orientation, *values[1:4])
            for vector, xyz in (
                (msg.angular_velocity, values[4:7]),
                (msg.linear_acceleration, values[7:]),
            ):
                vector.x, vector.y, vector.z = xyz
            self.imu.publish(msg)

    def _pose(self, state, stamp):
        from geometry_msgs.msg import PoseWithCovarianceStamped, TransformStamped
        from nav_msgs.msg import Odometry
        from std_msgs.msg import Float64
        from tf2_msgs.msg import TFMessage

        msg = Odometry()
        msg.header.stamp = stamp
        msg.header.frame_id = self.parent
        msg.child_frame_id = self.child
        pose = msg.pose.pose
        pose.position.x, pose.position.y, pose.position.z = state.position
        _orientation(pose.orientation, 0, 0, state.yaw_deg)
        msg.twist.twist.linear.x, msg.twist.twist.linear.y = state.velocity[:2]
        msg.twist.twist.angular.z = state.yaw_rate
        for i, value in enumerate((0.02, 0.02, 99999.0, 99999.0, 99999.0, 0.05)):
            msg.pose.covariance[i * 7] = msg.twist.covariance[i * 7] = value
        self.on_odom(msg)
        now = time.monotonic()
        if now - self.last < self.period:
            return
        self.last = now
        self.odom.publish(msg)
        self.leg.publish(PoseWithCovarianceStamped(header=msg.header, pose=msg.pose))
        self.distance.publish(Float64(data=state.ultrasound))
        if self.tf is not None:
            tf = TransformStamped(header=msg.header, child_frame_id=self.child)
            tf.transform.rotation = pose.orientation
            translation = tf.transform.translation
            translation.x, translation.y, translation.z = state.position
            self.tf.publish(TFMessage(transforms=[tf]))

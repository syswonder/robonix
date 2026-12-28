# SPDX-License-Identifier: MulanPSL-2.0
"""Ten-second real WIT ROS output probe. Never starts chassis or navigation."""

import argparse
import collections
import json
import math
from pathlib import Path
import sys
import time

ROOT = Path(__file__).resolve().parents[1]
sys.path[:0] = [str(ROOT), str(ROOT / "vendor")]
import rclpy
from rclpy.executors import SingleThreadedExecutor
from sensor_msgs.msg import Imu
from geometry_msgs.msg import Vector3Stamped
from wit_imu.configure import configure
from wit_ros2_imu.node import WitImuNode


def main():
    p = argparse.ArgumentParser(description=__doc__)
    p.add_argument("--port", required=True)
    p.add_argument("--output", required=True)
    args = p.parse_args()
    profile = configure(args.port)
    rclpy.init(args=["--ros-args", "-p", "port:=" + args.port, "-p", "baud:=115200"])
    node = WitImuNode()
    observer = rclpy.create_node("wit_inertial_probe")
    counts = collections.Counter()
    last = {}
    bad = collections.Counter()
    started = None

    def receive(label, msg):
        if started is None:
            return
        counts[label] += 1
        stamp = msg.header.stamp.sec + msg.header.stamp.nanosec / 1e9
        if stamp <= last.get(label, -math.inf):
            bad["nonmonotonic_" + label] += 1
        last[label] = stamp
        if label == "inertial":
            if msg.orientation_covariance[0] != -1:
                bad["orientation_validity"] += 1
            if not all(
                math.isfinite(v)
                for v in (
                    msg.linear_acceleration.x,
                    msg.linear_acceleration.y,
                    msg.linear_acceleration.z,
                    msg.angular_velocity.x,
                    msg.angular_velocity.y,
                    msg.angular_velocity.z,
                )
            ):
                bad["nonfinite"] += 1

    for label, topic, kind in [
        ("inertial", "/wit_10axis/inertial", Imu),
        ("imu", "/wit_10axis/data", Imu),
        ("gyro", "/wit_10axis/angular_velocity", Vector3Stamped),
        ("mag", "/wit_10axis/magnetic_raw", Vector3Stamped),
    ]:
        observer.create_subscription(
            kind, topic, lambda m, label=label: receive(label, m), 500
        )
    executor = SingleThreadedExecutor()
    executor.add_node(node)
    executor.add_node(observer)
    try:
        end = time.monotonic() + 1
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
        checksum_start = node.parser.bad_checksum
        started = time.monotonic()
        end = started + 10
        while time.monotonic() < end:
            executor.spin_once(timeout_sec=0.01)
        duration = time.monotonic() - started
        rates = {label: count / duration for label, count in counts.items()}
        result = {
            "duration_s": duration,
            "profile": profile,
            "counts": dict(counts),
            "rates_hz": rates,
            "errors": dict(bad),
            "checksum_errors": node.parser.bad_checksum - checksum_start,
            "motion_commands": 0,
            "device_saved": False,
        }
        result["passed"] = (
            not bad
            and result["checksum_errors"] == 0
            and all(
                95 <= rates.get(k, 0) <= 105 for k in ("inertial", "imu", "gyro", "mag")
            )
        )
        Path(args.output).write_text(json.dumps(result, indent=2) + "\n")
        print(json.dumps(result, indent=2))
    finally:
        executor.shutdown()
        observer.destroy_node()
        node.destroy_node()
        rclpy.shutdown()
    if not result["passed"]:
        raise SystemExit(1)


if __name__ == "__main__":
    main()

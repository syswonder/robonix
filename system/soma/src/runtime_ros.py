#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Internal Soma ROS 2 reader. Endpoints come exclusively from Atlas."""
from __future__ import annotations

import json
import math
import os
import select
import sys


def emit(payload: dict) -> None:
    print(json.dumps(payload, separators=(",", ":"), allow_nan=False), flush=True)


def finite_or_zero(value: float) -> float:
    v = float(value)
    return v if math.isfinite(v) else 0.0


def main() -> int:
    with open(sys.argv[1], encoding="utf-8") as config_file:
        config = json.load(config_file)
    try:
        from robonix_chronos_clock import wall_timestamp_ns
    except ImportError as exc:
        emit({"kind": "warning", "message": f"Chronos runtime reader unavailable in {sys.executable}: {exc}; install robonix-chronos-clock with this interpreter before starting the reader"})
        return 2
    try:
        import rclpy
        from nav_msgs.msg import Odometry
        from rclpy.qos import QoSProfile, ReliabilityPolicy
        from sensor_msgs.msg import JointState
    except Exception as exc:
        emit({"kind": "warning", "message": f"ROS 2 runtime reader unavailable: {exc}"})
        return 2

    def received_at_unix() -> float | None:
        try:
            return wall_timestamp_ns() / 1_000_000_000.0
        except OSError as exc:
            emit({"kind": "warning", "message": f"Chronos runtime sample timestamp failed: {exc}"})
            return None

    sources = config.get("sources", [])
    gripper_msg_cls = None
    deferred_warnings: list[str] = []
    if any(str(s.get("kind")) == "gripper_state" for s in sources):
        try:
            from gripper.msg import GripperState as gripper_msg_cls
        except Exception as exc:
            deferred_warnings.append(f"ROS 2 gripper.msg unavailable: {exc}")

    rclpy.init(args=None)
    node = rclpy.create_node("robonix_soma_runtime_state")
    try:
        subscriptions = []

        def qos(source: dict):
            profile = QoSProfile(depth=10)
            if str(source.get("qos", "")).lower() == "best_effort":
                profile.reliability = ReliabilityPolicy.BEST_EFFORT
            return profile

        for source in sources:
            provider = str(source["provider_id"])
            topic = str(source["topic"])
            kind = str(source["kind"])
            if kind == "joint_state":
                def on_joint(msg, provider_id=provider):
                    received = received_at_unix()
                    if received is None:
                        return
                    emit({
                        "kind": "joint_state",
                        "provider_id": provider_id,
                        "received_at_unix": received,
                        "names": list(msg.name),
                        "positions": [finite_or_zero(p) for p in msg.position],
                    })
                subscriptions.append(
                    node.create_subscription(JointState, topic, on_joint, qos(source))
                )
            elif kind == "gripper_state" and gripper_msg_cls is not None:
                def on_gripper(msg, provider_id=provider):
                    received = received_at_unix()
                    if received is None:
                        return
                    valid = bool(msg.opening_width_valid)
                    raw_width = float(msg.opening_width_m) if valid else 0.0
                    # (0, 0) means the provider does not know the acquisition time.
                    stamp = msg.stamp
                    stamp_unix = (
                        stamp.sec + stamp.nanosec * 1e-9
                        if (stamp.sec or stamp.nanosec)
                        else None
                    )
                    emit({
                        "kind": "gripper_state",
                        "provider_id": provider_id,
                        "received_at_unix": received,
                        "stamp_unix": stamp_unix,
                        "opening_width_valid": valid,
                        "opening_width_m": (
                            raw_width if (valid and math.isfinite(raw_width)) else None
                        ),
                        "grasp_state": int(msg.grasp_state),
                        "motion_state": int(msg.motion_state),
                    })
                subscriptions.append(
                    node.create_subscription(gripper_msg_cls, topic, on_gripper, qos(source))
                )
            elif kind == "odom":
                def on_odom(msg, provider_id=provider):
                    received = received_at_unix()
                    if received is None:
                        return
                    linear = msg.twist.twist.linear
                    angular = msg.twist.twist.angular
                    emit({
                        "kind": "odom",
                        "provider_id": provider_id,
                        "received_at_unix": received,
                        "linear": [
                            finite_or_zero(linear.x),
                            finite_or_zero(linear.y),
                            finite_or_zero(linear.z),
                        ],
                        "angular": [
                            finite_or_zero(angular.x),
                            finite_or_zero(angular.y),
                            finite_or_zero(angular.z),
                        ],
                    })
                subscriptions.append(
                    node.create_subscription(Odometry, topic, on_odom, qos(source))
                )

        if not subscriptions:
            reason = (
                deferred_warnings[0]
                if deferred_warnings
                else "runtime reader created no subscriptions"
            )
            emit({"kind": "warning", "message": reason})
            return 3
        emit({"kind": "ready", "subscriptions": len(subscriptions)})
        for warning in deferred_warnings:
            emit({"kind": "warning", "message": warning})
        while True:
            if select.select([sys.stdin], [], [], 0)[0] and not os.read(sys.stdin.fileno(), 1):
                return 0
            rclpy.spin_once(node, timeout_sec=0.2)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    raise SystemExit(main())

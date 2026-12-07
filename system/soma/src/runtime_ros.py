#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Subscribe to runtime state in the process with access to ROS 2."""
from __future__ import annotations

import json
import math
import os
import sys
import threading
import time
from pathlib import Path


_emit_lock = threading.Lock()


def emit(payload: dict) -> None:
    with _emit_lock:
        print(json.dumps(payload, separators=(",", ":"), allow_nan=False), flush=True)


def finite_or_zero(value: float) -> float:
    v = float(value)
    return v if math.isfinite(v) else 0.0


def main() -> int:
    config = json.loads(Path(sys.argv[1]).read_text(encoding="utf-8"))
    endpoint = config["atlas_endpoint"].removeprefix("http://").removeprefix("https://")
    os.environ.setdefault("ROBONIX_ATLAS", endpoint)
    try:
        from robonix_api import ATLAS, Transport
    except ImportError as exc:
        emit({"kind": "warning", "message": f"ROS 2 runtime reader unavailable: {exc}"})
        return 2

    ready = threading.Event()
    channels = []
    subscriptions = 0
    try:
        for source in config["sources"]:
            provider = source["provider_id"]
            kind = source["kind"]

            if kind == "joint_state":
                def on_joint(msg, provider_id=provider):
                    emit({
                        "kind": "joint_state",
                        "provider_id": provider_id,
                        "received_at_unix": time.time(),
                        "names": list(msg.name),
                        "positions": [finite_or_zero(p) for p in msg.position],
                    })
                callback = on_joint
            elif kind == "gripper_state":
                def on_gripper(msg, provider_id=provider):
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
                        "received_at_unix": time.time(),
                        "stamp_unix": stamp_unix,
                        "opening_width_valid": valid,
                        "opening_width_m": (
                            raw_width if (valid and math.isfinite(raw_width)) else None
                        ),
                        "grasp_state": int(msg.grasp_state),
                        "motion_state": int(msg.motion_state),
                    })
                callback = on_gripper
            elif kind == "odom":
                def on_odom(msg, provider_id=provider):
                    linear = msg.twist.twist.linear
                    angular = msg.twist.twist.angular
                    emit({
                        "kind": "odom",
                        "provider_id": provider_id,
                        "received_at_unix": time.time(),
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
                callback = on_odom
            else:
                continue

            def receive(msg, handler=callback):
                ready.wait()
                handler(msg)

            try:
                channel = ATLAS.connect_channel(
                    consumer_id=config["consumer_id"],
                    provider_id=provider,
                    contract_id=source["contract_id"],
                    transport=Transport.ROS2,
                )
                channels.append(channel)
                channel.subscribe(receive)
            except Exception as exc:
                print(f"{source['contract_id']} from {provider}: {exc}", file=sys.stderr)
            else:
                subscriptions += 1

        if not subscriptions:
            emit({"kind": "warning", "message": "runtime reader created no subscriptions"})
            return 3
        emit({"kind": "ready", "subscriptions": subscriptions})
        ready.set()
        sys.stdin.readline()
        return 0
    finally:
        ready.set()
        for channel in channels:
            try:
                channel.close()
            except Exception as exc:
                print(f"close {channel.contract_id} channel: {exc}", file=sys.stderr)


if __name__ == "__main__":
    raise SystemExit(main())

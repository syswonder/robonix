# SPDX-License-Identifier: MulanPSL-2.0
"""Odometry feedback for bounded Webots commands. No ROS dependencies."""

import math
import time


def yaw(q):
    return math.atan2(2 * (q.w * q.z + q.x * q.y), 1 - 2 * (q.y**2 + q.z**2))


def drive_to_target(read, publish, target, limit, *, turn=False):
    """Return an error string on failure. Caller always publishes a final stop."""
    if not math.isfinite(limit) or limit <= 0 or not math.isfinite(target):
        return "Invalid Webots motion limit or target"
    deadline = time.monotonic() + 25  # Stay below the Gateway's 30 s action deadline.
    # Limit peak speed so a delayed stop stays within a short braking
    # distance even when the wheel encoders disagree during a turn.
    limit = min(limit, 0.35 if turn else 0.12)
    previous = None
    progress = 0.0
    velocity = 0.0
    last_stamp = None
    direction = math.copysign(1.0, target)
    tolerance = math.radians(1) if turn else 0.006
    while time.monotonic() < deadline:
        sample = read()
        if sample is None or time.monotonic() - sample[0] > 3:
            return "No fresh Webots odometry"
        _, stamp, pose = sample
        if last_stamp is not None and stamp < last_stamp:
            return "Webots odometry clock reset"
        old_progress = progress
        if previous is not None:
            if turn:
                progress += math.remainder(
                    yaw(pose.orientation) - yaw(previous.orientation), math.tau
                )
            else:
                heading = yaw(previous.orientation)
                progress += (pose.position.x - previous.position.x) * math.cos(
                    heading
                ) + (pose.position.y - previous.position.y) * math.sin(heading)
        if last_stamp is not None and stamp > last_stamp:
            velocity = max(
                0.0, direction * (progress - old_progress) / (stamp - last_stamp)
            )
        previous = pose
        last_stamp = stamp
        remaining = abs(target) - direction * progress
        if not math.isfinite(remaining):
            return "Invalid Webots odometry"
        if remaining <= min(tolerance, abs(target) / 4):
            return None
        # TIAGo wheel acceleration is limited in Webots. Estimate the
        # braking distance from pose deltas, not the smoothed Twist.
        acceleration = 2.25 if turn else 0.5
        braking = velocity**2 / (2 * acceleration)
        publish(direction * min(limit, max(0.0, 12 * (remaining - braking))))
        time.sleep(0.02)
    return "Webots move timed out"

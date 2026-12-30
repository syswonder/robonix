# SPDX-License-Identifier: Apache-2.0
import math
import time


def command(msg):
    """Translate MoveCommand into forward speed, yaw rate and open-loop seconds."""
    if not all(
        math.isfinite(getattr(msg, k))
        for k in (
            "forward_m",
            "rotate_deg",
            "linear_x",
            "linear_y",
            "linear_z",
            "angular_x",
            "angular_y",
            "angular_z",
            "duration_sec",
        )
    ):
        raise ValueError("non-finite motion command")
    if msg.forward_m:
        x, yaw = math.copysign(0.3, msg.forward_m), 0.0
        duration = abs(msg.forward_m / x)
    elif msg.rotate_deg:
        x, yaw = 0.0, math.copysign(0.6, msg.rotate_deg)
        duration = abs(math.radians(msg.rotate_deg) / yaw)
    else:
        if msg.linear_y or msg.linear_z or msg.angular_x or msg.angular_y:
            raise ValueError("R550 supports linear_x and angular_z only")
        x = max(-0.5, min(0.5, msg.linear_x))
        yaw = max(-1.0, min(1.0, msg.angular_z))
        duration = msg.duration_sec or 1.0
    if not 0 < duration <= 15:
        raise ValueError("motion duration must be in (0, 15] seconds")
    return x, yaw, duration


def execute(msg, publisher, twist, stopped, context, check_motion):
    velocity = twist()
    velocity.linear.x, velocity.angular.z, duration = command(msg)
    deadline = time.monotonic() + duration
    try:
        while True:
            # Check before the deadline so a cancel during the last wait is not a success.
            if stopped.is_set() or (context is not None and not context.is_active()):
                raise RuntimeError("motion interrupted")
            check_motion()
            if (remaining := deadline - time.monotonic()) <= 0:
                break
            publisher.publish(velocity)
            stopped.wait(min(0.1, remaining))
    finally:
        publisher.publish(twist())

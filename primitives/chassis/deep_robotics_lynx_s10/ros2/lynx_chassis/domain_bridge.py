"""Isolated DDS: no /ODOM or posture writes, gated gait and final velocity timeout."""

import math, os, signal, threading, time
import rclpy
from rclpy.context import Context
from rclpy.node import Node
from rclpy.executors import MultiThreadedExecutor
from drdds.msg import MotionInfo, NavCmd, Gait, FaultEventArray
from std_msgs.msg import String
import json
from .chassis_status import velocity_limits, NAV_GAITS, MODES, gait_relay_allowed, fault_snapshot


def main():
    max_v, max_w = velocity_limits()
    robot = Context()
    private = Context()
    rclpy.init(
        args=[],
        context=robot,
        domain_id=int(os.environ.get("LYNX_ROBOT_DOMAIN_ID", "0")),
    )
    rclpy.init(
        args=[], context=private, domain_id=int(os.environ.get("ROS_DOMAIN_ID", "80"))
    )
    rn = Node("outdoor_native_domain", context=robot)
    pn = Node("outdoor_private_domain", context=private)
    info = pn.create_publisher(MotionInfo, "/MOTION_INFO", 10)
    diagnostics = pn.create_publisher(String, '/outdoor/chassis_diagnostics', 10)
    rn.create_subscription(FaultEventArray, '/fault_aggregator',
        lambda msg: diagnostics.publish(String(data=json.dumps(fault_snapshot(msg)))),
        rclpy.qos.qos_profile_sensor_data)
    native_motion = [None, -math.inf]
    chassis = [{}, -math.inf]

    def motion(msg):
        native_motion[:] = [msg, time.monotonic()]
        info.publish(msg)

    def chassis_status(msg):
        try:
            value = json.loads(msg.data)
            if isinstance(value, dict):
                chassis[:] = [value, time.monotonic()]
        except (ValueError, TypeError):
            pass

    rn.create_subscription(MotionInfo, "/MOTION_INFO", motion, 10)
    pn.create_subscription(String, "/outdoor/chassis_state", chassis_status, 10)
    if (
        os.environ.get("LYNX_ALLOW_MOTION") == "1"
        and os.environ.get("LYNX_ALLOW_GAIT") == "1"
    ):
        gait_output = rn.create_publisher(Gait, "/GAIT", 10)

        def gait_request(msg):
            now = time.monotonic()
            actual, at = native_motion
            body, body_at = chassis
            target = NAV_GAITS.get(msg.data)
            mode_age = body.get("mode_feedback_age_s")
            if actual is None or not gait_relay_allowed(
                target,
                actual.data.motion_state.state,
                now - at,
                MODES.get(body.get("control_mode")),
                mode_age,
                now - body_at,
                pn.count_publishers("/outdoor/gait_name"),
            ):
                return
            command = Gait()
            command.data.gait = target
            gait_output.publish(command)

        pn.create_subscription(String, "/outdoor/gait_name", gait_request, 10)
    output = None
    latest = [None, -math.inf]
    stop = threading.Event()
    if os.environ.get("LYNX_ALLOW_MOTION") == "1":
        output = rn.create_publisher(NavCmd, "/NAV_CMD", 10)

        def receive(msg):
            latest[:] = [msg, time.monotonic()]

        pn.create_subscription(NavCmd, "/NAV_CMD", receive, 10)

        def tick():
            message = NavCmd()
            raw, at = latest
            if (
                not stop.is_set()
                and raw is not None
                and time.monotonic() - at < 0.35
                and pn.count_publishers("/NAV_CMD") <= 1
            ):
                x, yaw = raw.data.x_vel, raw.data.yaw_vel
                if math.isfinite(x) and math.isfinite(yaw):
                    message.data.x_vel = max(0.0, min(max_v, x))
                    message.data.y_vel = 0.0
                    message.data.yaw_vel = max(-max_w, min(max_w, yaw))
            output.publish(message)

        rn.create_timer(0.05, tick)
    rex = MultiThreadedExecutor(context=robot)
    rex.add_node(rn)
    pex = MultiThreadedExecutor(context=private)
    pex.add_node(pn)
    signal.signal(signal.SIGINT, lambda *_: stop.set())
    signal.signal(signal.SIGTERM, lambda *_: stop.set())
    for executor in (rex, pex):
        threading.Thread(target=executor.spin, daemon=True).start()
    stop.wait()
    rex.shutdown()
    pex.shutdown()
    if output is not None:
        for _ in range(20):
            output.publish(NavCmd())
            time.sleep(0.05)
    rn.destroy_node()
    pn.destroy_node()
    rclpy.try_shutdown(context=robot)
    rclpy.try_shutdown(context=private)


if __name__ == "__main__":
    main()

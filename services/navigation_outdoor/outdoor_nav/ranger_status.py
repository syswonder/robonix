"""Read Ranger feedback only. The driver may republish cached state on CAN loss."""
import json
import socket
import struct
import time


def status(msg, can_state):
    state, mode, fault = msg.vehicle_state, msg.control_mode, msg.error_code
    if can_state != (state, mode, fault):
        return None
    return dict(ready=(state == 0 and mode == 1 and fault == 0),
                vehicle_state=state, error_code=fault, control_mode_id=mode,
                control_mode={0: "standby", 1: "navigation", 2: "uart", 3: "remote"}.get(mode, "unknown"),
                battery_voltage=round(msg.battery_voltage, 2), motion_mode=msg.motion_mode)


def main():
    import rclpy
    from ranger_msgs.msg import SystemState
    from std_msgs.msg import String

    rclpy.init()
    node = rclpy.create_node("ranger_status_bridge")
    pub = node.create_publisher(String, "/outdoor/chassis_status", 10)
    bus = socket.socket(socket.AF_CAN, socket.SOCK_RAW, socket.CAN_RAW)
    bus.setsockopt(socket.SOL_CAN_RAW, socket.CAN_RAW_FILTER,
                   struct.pack("=II", 0x211, 0xC00007FF))
    bus.bind(("can_ranger",))
    bus.setblocking(False)
    last = -1.

    def receive(msg):
        nonlocal last
        now = time.monotonic()
        if now - last < .09:
            return
        last = now
        current = None
        while True:
            try:
                frame = bus.recv(16)
            except BlockingIOError:
                break
            if len(frame) == 16 and frame[4] == 8:
                current = struct.unpack_from(">BB2xH", frame, 8)
        stamp = msg.header.stamp
        age = node.get_clock().now().nanoseconds * 1e-9 - stamp.sec - stamp.nanosec * 1e-9
        data = status(msg, current)
        if -.1 <= age < .5 and data is not None:
            pub.publish(String(data=json.dumps(data, allow_nan=False)))

    node.create_subscription(SystemState, "/system_state", receive, 1)
    try:
        rclpy.spin(node)
    finally:
        bus.close()
        node.destroy_node()
        rclpy.try_shutdown()


if __name__ == "__main__":
    main()

#!/usr/bin/env python3
from __future__ import annotations

import sys
import time

import cv2
import rclpy
from cv_bridge import CvBridge
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import Image


class GrayscaleViewer(Node):
    def __init__(self, input_topic: str) -> None:
        super().__init__("robonix_grayscale_viewer")

        self.input_topic = input_topic
        self.bridge = CvBridge()
        self.latest_gray = None
        self.frame_count = 0

        self.subscription = self.create_subscription(
            Image,
            input_topic,
            self.image_callback,
            qos_profile_sensor_data,
        )

        self.get_logger().info(
            f"Subscribing to {input_topic}"
        )

    def image_callback(self, msg: Image) -> None:
        try:
            bgr = self.bridge.imgmsg_to_cv2(
                msg,
                desired_encoding="bgr8",
            )

            self.latest_gray = cv2.cvtColor(
                bgr,
                cv2.COLOR_BGR2GRAY,
            )

            self.frame_count += 1

            if self.frame_count % 150 == 0:
                self.get_logger().info(
                    f"Received {self.frame_count} frames"
                )

        except Exception as exc:
            self.get_logger().error(
                f"Image conversion failed: {exc}"
            )


def main() -> int:
    input_topic = (
        sys.argv[1]
        if len(sys.argv) > 1
        else "/camera_435i/color/image_raw"
    )

    rclpy.init()

    node = GrayscaleViewer(input_topic)

    window_name = sys.argv[2] if len(sys.argv) > 2 else "Robonix Grayscale"

    try:
        cv2.namedWindow(
            window_name,
            cv2.WINDOW_NORMAL,
        )

        while rclpy.ok():
            rclpy.spin_once(node, timeout_sec=0.01)

            if node.latest_gray is not None:
                cv2.imshow(
                    window_name,
                    node.latest_gray,
                )

                key = cv2.waitKey(1) & 0xFF

                if key in (ord("q"), 27):
                    break
            else:
                time.sleep(0.01)

    finally:
        cv2.destroyAllWindows()
        node.destroy_node()
        rclpy.shutdown()

    return 0


if __name__ == "__main__":
    raise SystemExit(main())

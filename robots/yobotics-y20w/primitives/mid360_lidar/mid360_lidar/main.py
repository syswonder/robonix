#!/usr/bin/env python3
"""Livox MID-360 Robonix primitive provider."""

import logging

from robonix_api import Err, Ok, Primitive


PROVIDER_ID = "mid360_lidar"
LIDAR3D_CONTRACT = "robonix/primitive/lidar/lidar3d"

provider = Primitive(
    id=PROVIDER_ID,
    namespace="robonix/primitive/lidar",
)

logging.basicConfig(
    level=logging.INFO,
    format="[mid360_lidar] %(levelname)s %(message)s",
)
log = logging.getLogger("mid360_lidar")


@provider.on_init
def init(cfg: dict):
    """
    Register an existing ROS 2 PointCloud2 topic as the Robonix
    standard three-dimensional lidar capability.
    """

    pointcloud_topic = str(
        cfg.get("pointcloud_topic", "/livox/lidar")
    ).strip()

    qos = str(
        cfg.get("qos", "sensor_data")
    ).strip()

    if not pointcloud_topic:
        return Err("pointcloud_topic cannot be empty")

    if not pointcloud_topic.startswith("/"):
        return Err(
            f"pointcloud_topic must start with '/': {pointcloud_topic}"
        )

    supported_qos = {
        "sensor_data",
        "best_effort",
        "reliable",
        "latched",
        "transient_local",
    }

    if qos not in supported_qos:
        return Err(
            f"unsupported qos '{qos}', expected one of "
            f"{sorted(supported_qos)}"
        )

    # This does not create another ROS publisher.
    # livox_ros_driver2 remains the actual publisher of /livox/lidar.
    provider.declare_ros2_topic(
        LIDAR3D_CONTRACT,
        pointcloud_topic,
        qos=qos,
        description=(
            "Livox MID-360 three-dimensional point cloud "
            "using sensor_msgs/msg/PointCloud2"
        ),
    )

    log.info(
        "registered contract=%s topic=%s qos=%s",
        LIDAR3D_CONTRACT,
        pointcloud_topic,
        qos,
    )

    return Ok()


@provider.on_activate
def activate():
    log.info("MID-360 primitive activated")
    return Ok()


@provider.on_deactivate
def deactivate():
    log.info("MID-360 primitive deactivated")
    return Ok()


@provider.on_shutdown
def shutdown():
    log.info("MID-360 primitive shutdown")
    return Ok()


if __name__ == "__main__":
    provider.run()

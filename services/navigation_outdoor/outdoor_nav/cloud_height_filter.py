"""Filter a point cloud by a distance-graded minimum height before scan projection."""

import numpy as np
import rclpy
from rclpy.duration import Duration
from rclpy.node import Node
from rclpy.qos import qos_profile_sensor_data
from sensor_msgs.msg import PointCloud2, PointField
from tf2_ros import Buffer, TransformListener

from .core.height_filter import body_band, exclude_self_body, filter_xyz


def supported_returns(xyz, intensity, line):
    """Reject isolated weak MID360 echoes, preserving near and clustered hits."""
    x, y = xyz[:2]
    r2 = x * x + y * y
    suspect = ((intensity >= 0) & (intensity <= 1) &
               ((line == 2) | (line == 3)) & (x > 0) &
               (r2 > 1.0) & (r2 < 2.0**2))
    keep = np.ones(len(x), dtype=bool)
    indices = np.flatnonzero(suspect)
    # Bound CPU even for dense dark objects. Keep uncertain frames intact.
    if not len(indices) or len(indices) > 128:
        return keep
    near = r2 < 2.13**2
    nx, ny, weak = x[near], y[near], suspect[near]
    for i in indices:
        # A vertical pole can have returns at very different heights.
        neighbors = (nx - x[i])**2 + (ny - y[i])**2 <= .12**2
        keep[i] = np.count_nonzero(neighbors) >= 3 or np.any(~weak[neighbors])
    return keep


def rotation(transform):
    q = transform.transform.rotation
    x, y, z, w = q.x, q.y, q.z, q.w
    return np.array([
        [1 - 2 * (y * y + z * z), 2 * (x * y - z * w), 2 * (x * z + y * w)],
        [2 * (x * y + z * w), 1 - 2 * (x * x + z * z), 2 * (y * z - x * w)],
        [2 * (x * z - y * w), 2 * (y * z + x * w), 1 - 2 * (x * x + y * y)],
    ])


class CloudHeightFilter(Node):
    def __init__(self):
        super().__init__("outdoor_cloud_height_filter")
        self.near = float(self.declare_parameter("near_m", 0.2).value)
        self.far = float(self.declare_parameter("far_m", 0.5).value)
        self.ramp = float(self.declare_parameter("ramp_m", 8.0).value)
        self.ceiling = float(self.declare_parameter("max_m", 0.7).value)
        self.lidar_height = float(self.declare_parameter("lidar_height_m", 0.42).value)
        if not (0 <= self.near <= self.far < self.ceiling
                and self.ramp > 0 and self.lidar_height > 0):
            raise ValueError("Invalid graded height parameters")
        # A ceiling below the far threshold would delete every far point,
        # including real obstacles, so keep a thin band above either value.
        requested = self.ceiling
        self.ceiling = max(self.ceiling, self.far + 0.2)
        if self.ceiling != requested:
            self.get_logger().warn(
                "cloud_max_height_m %.2f is below the far height threshold; "
                "using %.2f for far points" % (requested, self.ceiling)
            )
        self.ranger_mid360 = self.declare_parameter("ranger_mid360", False).value
        self.buffer = Buffer(cache_time=Duration(seconds=2.0))
        self.listener = TransformListener(self.buffer, self)
        self.publisher = self.create_publisher(PointCloud2, "/outdoor/cloud_for_scan", 10)
        self.create_subscription(PointCloud2, "cloud_in", self.receive, qos_profile_sensor_data)

    def receive(self, msg):
        offsets, datatypes = {}, {}
        for field in msg.fields:
            if field.name in ("x", "y", "z"):
                offsets[field.name], datatypes[field.name] = field.offset, field.datatype
        if len(offsets) != 3 or msg.is_bigendian:
            return
        if any(kind != PointField.FLOAT32 for kind in datatypes.values()):
            return
        count = msg.width * msg.height
        step = msg.point_step
        if (not count or any(offset + 4 > step for offset in offsets.values())
                or msg.row_step < msg.width * step
                or len(msg.data) < msg.height * msg.row_step):
            return
        # Organized clouds can have row padding. Preserve all extra MID360 fields.
        raw = np.ndarray(
            (msg.height, msg.width, step), dtype=np.uint8, buffer=msg.data,
            strides=(msg.row_step, step, 1),
        ).reshape(count, step)
        xyz = np.stack([
            raw[:, offsets[name]:offsets[name] + 4].copy().view(np.float32).reshape(-1)
            for name in ("x", "y", "z")
        ])
        frame = msg.header.frame_id or "base_link"
        # On this Ranger the transform already places the sensor above ground.
        ranger = self.ranger_mid360 and frame == "livox_frame"
        if ranger:
            valid_return = np.any(xyz != 0, axis=0)
        height_offset = 0.0 if ranger else self.lidar_height
        timeout = Duration(seconds=0.0 if ranger else 0.05)
        if frame != "base_link":
            try:
                transform = self.buffer.lookup_transform(
                    "base_link", frame, msg.header.stamp, timeout=timeout
                )
            except Exception:
                return  # No live transform: leave the scan stale rather than trust raw axes.
            xyz = rotation(transform) @ xyz + np.array([
                transform.transform.translation.x,
                transform.transform.translation.y,
                transform.transform.translation.z,
            ])[:, None]
        # Judge height above the ground in a gravity-aligned frame: the robot's
        # own pitch/roll (e.g. standing on a step) must not turn the rising
        # ground into an obstacle ahead. Falls back to the body frame when the
        # map transform is unavailable.
        keep = ~exclude_self_body(xyz[0], xyz[1])
        try:
            level = self.buffer.lookup_transform(
                "map", "base_link", msg.header.stamp, timeout=timeout
            )
        except Exception:
            near, far, ceiling = body_band(
                self.near, self.far, self.ceiling, height_offset
            )
            keep &= filter_xyz(xyz[0], xyz[1], xyz[2], near, far, self.ramp, ceiling)
        else:
            origin = np.array([
                level.transform.translation.x,
                level.transform.translation.y,
                level.transform.translation.z,
            ])[:, None]
            points = rotation(level) @ xyz + origin
            keep &= filter_xyz(
                points[0] - origin[0],
                points[1] - origin[1],
                points[2] - origin[2] + height_offset,
                self.near, self.far, self.ramp, self.ceiling,
            )
        if ranger:
            keep &= valid_return
            fields = {f.name: f for f in msg.fields}
            intensity, line = fields.get("intensity"), fields.get("line")
            if (intensity and line and intensity.datatype == PointField.FLOAT32
                    and intensity.offset + 4 <= msg.point_step
                    and line.datatype == PointField.UINT8 and line.offset < msg.point_step):
                idx = np.flatnonzero(keep)
                values = raw[idx, intensity.offset:intensity.offset + 4].copy().view("<f4").ravel()
                keep[idx] = supported_returns(xyz[:, idx], values, raw[idx, line.offset])
        out = PointCloud2()
        out.header.stamp = msg.header.stamp
        out.header.frame_id = "base_link"
        out.height = 1
        out.width = int(keep.sum())
        out.fields = msg.fields
        out.is_bigendian = False
        out.point_step = msg.point_step
        out.row_step = out.width * msg.point_step
        out.is_dense = msg.is_dense
        data = raw[keep].copy()
        for name, values in zip(("x", "y", "z"), xyz):
            offset = offsets[name]
            data[:, offset:offset + 4] = (
                values[keep].astype(np.float32).view(np.uint8).reshape(-1, 4)
            )
        out.data = data.tobytes()
        self.publisher.publish(out)


def main():
    rclpy.init()
    node = CloudHeightFilter()
    try:
        rclpy.spin(node)
    finally:
        node.destroy_node()
        rclpy.shutdown()


if __name__ == "__main__":
    main()

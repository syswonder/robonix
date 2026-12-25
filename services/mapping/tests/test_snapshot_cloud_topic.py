# SPDX-License-Identifier: MulanPSL-2.0
"""Saved maps take the cloud from the topic Atlas registered, not its old name."""
import os
import struct
import tempfile
import threading
import unittest
from unittest import mock

try:
    import rclpy
    from nav_msgs.msg import OccupancyGrid
    from rclpy.executors import SingleThreadedExecutor
    from rclpy.qos import DurabilityPolicy, QoSProfile
    from sensor_msgs.msg import PointCloud2, PointField
except ImportError:
    rclpy = None

from mapping_rbnx import map_ops

ROOT = os.path.dirname(os.path.dirname(os.path.abspath(__file__)))
ORIGINAL = "/robonix/map/cloud"
RENAMED = "/robonix/map/cloud__abc12345"


def cloud(x):
    fields = [PointField(name=n, offset=4 * i, datatype=PointField.FLOAT32, count=1)
              for i, n in enumerate("xyz")]
    return PointCloud2(height=1, width=1, fields=fields, point_step=12, row_step=12,
                       data=struct.pack("<3f", x, 0.0, 0.0), is_dense=True)


@unittest.skipIf(rclpy is None, "needs ROS 2")
class SnapshotCloudTopicTests(unittest.TestCase):
    def setUp(self):
        context = rclpy.Context()
        rclpy.init(context=context)
        self.addCleanup(context.try_shutdown)
        node = rclpy.create_node("renamed_cloud_test", context=context)
        self.addCleanup(node.destroy_node)
        latched = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        grid = OccupancyGrid(data=[0])
        grid.info.width = grid.info.height = 1
        grid.info.resolution = 0.05
        for kind, topic, msg in ((OccupancyGrid, "/map", grid),
                                 (PointCloud2, ORIGINAL, cloud(1.0)),
                                 (PointCloud2, RENAMED, cloud(2.0))):
            node.create_publisher(kind, topic, latched).publish(msg)
        executor = SingleThreadedExecutor(context=context)
        executor.add_node(node)
        spinner = threading.Thread(target=executor.spin, daemon=True)
        spinner.start()
        self.addCleanup(spinner.join, 5)
        self.addCleanup(executor.shutdown)
        self.addCleanup(map_ops.set_cloud_topic, "")
        map_ops.set_cloud_topic(RENAMED)

    def check(self, export):
        with tempfile.TemporaryDirectory() as out:
            export(out)
            with open(os.path.join(out, "cloud.pcd"), "rb") as fh:
                points = fh.read().split(b"DATA binary\n", 1)[1]
        self.assertEqual(struct.unpack("<3f", points), (2.0, 0.0, 0.0))

    def test_save_map(self):
        self.check(map_ops._run_preview_snapshot)

    def test_shutdown_snapshot(self):
        from mapping_rbnx import atlas_bridge
        with mock.patch.object(atlas_bridge, "PKG_HOST_DIR", ROOT):
            self.check(atlas_bridge._export_map_snapshot)


if __name__ == "__main__":
    unittest.main()

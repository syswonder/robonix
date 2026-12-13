# SPDX-License-Identifier: MulanPSL-2.0
"""Pure-Python regression tests for Scene's Atlas/ROS observation wiring."""

import asyncio
from pathlib import Path
import unittest
from unittest.mock import Mock, patch

from robonix_api import Ros2Params, Transport
from scene_service.ingest import ros_subscribers

MODULE_PATH = Path(ros_subscribers.__file__)


class RosContractQosTests(unittest.TestCase):
    def test_channel_owns_the_subscription_and_is_closed_on_shutdown(self):
        async def run():
            channel = Mock(endpoint="/mapping/pose", params=Ros2Params("reliable"))
            message = object()
            channel.subscribe.side_effect = lambda write, *, qos: write(message)
            spec = ros_subscribers.TopicSpec("pose", "robonix/service/map/pose", "mapping")
            hub = ros_subscribers.SubscribersHub("scene")
            with (
                patch.object(ros_subscribers, "_subscription_qos", return_value="reliable"),
                patch.object(ros_subscribers.ATLAS, "connect_channel", return_value=channel) as connect,
            ):
                self.assertTrue(await hub.add_spec(spec))
                self.assertFalse(await hub.add_spec(spec))
                connect.assert_called_once_with(
                    consumer_id="scene", provider_id="mapping",
                    contract_id=spec.contract_id, transport=Transport.ROS2,
                )
            self.assertIs(hub.latest("pose")[0], message)
            await hub.stop()
            channel.close.assert_called_once_with()
            self.assertFalse(hub.has("pose"))

        asyncio.run(run())

    def test_failed_subscription_retries_cleanup_before_opening_another_channel(self):
        async def run():
            channel = Mock(params=Ros2Params("reliable"))
            channel.subscribe.side_effect = RuntimeError("subscription failed")
            channel.close.side_effect = [RuntimeError("close failed"), None]
            next_channel = Mock(params=Ros2Params("reliable"))
            hub = ros_subscribers.SubscribersHub("scene")
            spec = ros_subscribers.TopicSpec("pose", "robonix/service/map/pose", "mapping")
            with (
                patch.object(ros_subscribers, "_subscription_qos", return_value="reliable"),
                patch.object(ros_subscribers.ATLAS, "connect_channel",
                             side_effect=[channel, next_channel]),
            ):
                self.assertFalse(await hub.add_spec(spec))
                self.assertFalse(hub.has("pose"))
                self.assertTrue(await hub.add_spec(spec))
            self.assertEqual(channel.close.call_count, 2)
            await hub.stop()
            next_channel.close.assert_called_once_with()

        asyncio.run(run())

    def test_scene_uses_canonical_lidar_and_chassis_odom_contracts(self):
        service = (Path(MODULE_PATH).parents[1] / "service.py").read_text(
            encoding="utf-8"
        )
        self.assertIn("robonix/primitive/lidar/lidar3d", service)
        self.assertIn("robonix/primitive/chassis/odom", service)
        self.assertNotIn("robonix/primitive/lidar/pointcloud", service)

    def test_docker_runtime_supports_interface_bound_cyclonedds(self):
        scene_root = Path(MODULE_PATH).parents[2]
        dockerfile = (scene_root / "docker" / "Dockerfile").read_text(
            encoding="utf-8"
        )
        start = (scene_root / "scripts" / "start.sh").read_text(
            encoding="utf-8"
        )
        self.assertIn("ros-$ROS_DISTRO-rmw-cyclonedds-cpp", dockerfile)
        self.assertIn('-e CYCLONEDDS_URI="${CYCLONEDDS_URI:-}"', start)
        self.assertIn(
            '-e ROBONIX_PROVIDER_BIND_HOST="${ROBONIX_PROVIDER_BIND_HOST:-0.0.0.0}"',
            start,
        )
        self.assertIn(
            '-e ROBONIX_ADVERTISE_HOST="${ROBONIX_ADVERTISE_HOST:-}"', start
        )
        self.assertIn(
            '-e SCENE_ANNOTATIONS_DIR="${SCENE_ANNOTATIONS_DIR:-/data/robonix/scene_annotations}"',
            start,
        )


if __name__ == "__main__":
    unittest.main()

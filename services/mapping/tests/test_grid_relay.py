"""Saved-grid publication regressions using temporary maps and mocked ROS nodes."""
from pathlib import Path
import io
import tempfile
import unittest
from unittest.mock import Mock

import numpy as np
from PIL import Image
import yaml
from nav_msgs.msg import OccupancyGrid
from builtin_interfaces.msg import Time
from rclpy.qos import QoSProfile, DurabilityPolicy

from mapping_rbnx.grid_edits import Store
from mapping_rbnx.grid_relay import Relay


class FixedGridPublicationTests(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        self.base = np.array([[0, 254, 205], [254, 254, 0]], dtype=np.uint8)
        self.write_map('lab')
        self.state = dict(map_id='lab', mode='localization', generation=1)
        self.node, self.on_grid = Mock(), Mock()
        self.node.get_clock.return_value.now.return_value.to_msg.return_value = Time(sec=1)
        qos = QoSProfile(depth=1, durability=DurabilityPolicy.TRANSIENT_LOCAL)
        self.relay = Relay(self.node, '/map', self.root, lambda: self.state, self.on_grid, qos)
        self.pub = self.node.create_publisher.return_value

    def write_map(self, name):
        path = self.root / name
        path.mkdir(exist_ok=True)
        Image.fromarray(self.base).save(path / 'occupancy.pgm')
        (path / 'occupancy.yaml').write_text(yaml.safe_dump(dict(
            image='occupancy.pgm', resolution=.05, origin=[0, 0, 0],
            negate=0, occupied_thresh=.65, free_thresh=.196)))

    def test_unchanged_timer_and_engine_updates_publish_once(self):
        for _ in range(40):
            self.relay.publish()
        self.relay.receive(OccupancyGrid())
        self.assertEqual(self.pub.publish.call_count, 1)
        self.assertEqual(self.on_grid.call_count, 1)

    def test_generation_and_map_change_republish(self):
        self.relay.publish()
        self.state['generation'] += 1
        self.relay.publish()
        self.write_map('other')
        self.state['map_id'] = 'other'
        self.relay.publish()
        self.assertEqual(self.pub.publish.call_count, 3)

    def test_edit_and_restore_republish_correct_cells(self):
        self.relay.publish()
        original = list(self.pub.publish.call_args.args[0].data)
        store = Store(self.root / 'lab')
        pixels = self.base.copy()
        pixels[0, 0] = 254
        data = io.BytesIO()
        Image.fromarray(pixels).save(data, format='PNG')
        store.save(data.getvalue(), store.revision(), store.fingerprint)
        self.relay.publish()
        self.assertNotEqual(list(self.pub.publish.call_args.args[0].data), original)
        store.save(b'', store.revision(), store.fingerprint, restore=True)
        self.relay.publish()
        self.assertEqual(list(self.pub.publish.call_args.args[0].data), original)
        self.assertEqual(self.pub.publish.call_count, 3)

    def test_mapping_keeps_live_source_and_return_republishes_saved(self):
        self.relay.publish()
        self.state.update(mode='mapping', generation=2)
        live = OccupancyGrid()
        live.info.width = 12
        self.relay.receive(live)
        self.relay.publish()
        self.assertIs(self.pub.publish.call_args.args[0], live)
        self.state.update(mode='localization', generation=3)
        self.relay.publish()
        self.assertEqual(self.pub.publish.call_count, 4)
        self.assertEqual(self.pub.publish.call_args.args[0].info.width, 3)

    def test_publish_failure_retries_without_latching_failure(self):
        self.pub.publish.side_effect = [RuntimeError('fixture publish failure'), None]
        self.relay.publish()
        self.assertTrue(self.relay.status['error'])
        self.relay.publish()
        self.relay.publish()
        self.assertEqual(self.pub.publish.call_count, 2)
        self.assertEqual(self.relay.status['error'], '')

    def test_missing_selected_map_does_not_republish_previous_grid(self):
        self.relay.publish()
        self.state['map_id'] = 'missing'
        self.relay.publish()
        self.assertTrue(self.relay.status['error'])
        self.assertEqual(self.pub.publish.call_count, 1)
        self.write_map('missing')
        self.relay.publish()
        self.assertEqual(self.pub.publish.call_count, 2)



if __name__ == "__main__":
    unittest.main()

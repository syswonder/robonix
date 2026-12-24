"""In-memory checks for the optional Ranger sensor and command pipeline."""

from types import SimpleNamespace as NS
from unittest.mock import Mock

import numpy as np
import pytest

pytest.importorskip("rclpy")
from geometry_msgs.msg import TransformStamped
from sensor_msgs.msg import PointCloud2, PointField

from outdoor_nav.cloud_height_filter import CloudHeightFilter
from outdoor_nav.runtime import OutdoorExecutor


def project(points, enabled, level=True, frame="livox_frame"):
    # Use the recorded MID360 layout and sensor offset. No ROS graph is needed.
    raw = np.zeros(len(points), dtype=[("x", "<f4"), ("y", "<f4"), ("z", "<f4"),
                                      ("intensity", "<f4"), ("tag", "u1"),
                                      ("line", "u1"), ("timestamp", "<f8")])
    for i, (x, y, z, strength, line) in enumerate(points):
        raw[i] = (x - .18, y, z - .425, strength, 0, line, 0)
    msg = PointCloud2(height=1, width=len(raw), point_step=26, row_step=raw.nbytes)
    msg.fields = [PointField(name=k, offset=raw.dtype.fields[k][1], datatype=d, count=1)
                  for k, d in zip(raw.dtype.names, [7, 7, 7, 7, 2, 2, 8])]
    msg.header.frame_id = frame
    msg.data = raw.tobytes()

    def lookup(target, *args, **kwargs):
        tf = TransformStamped()
        tf.transform.rotation.w = 1.
        if target == "base_link":
            tf.transform.translation.x, tf.transform.translation.z = .18, .425
        elif not level:
            raise RuntimeError("no map transform")
        return tf

    node = NS(near=.2, far=.5, ramp=8., ceiling=.7, lidar_height=.42,
              ranger_mid360=enabled, buffer=NS(lookup_transform=lookup), publisher=Mock())
    CloudHeightFilter.receive(node, msg)
    node.publisher.publish.assert_called_once()
    result = node.publisher.publish.call_args.args[0]
    assert msg.header.frame_id == frame and result.header.frame_id == "base_link"
    return np.frombuffer(result.data, dtype=raw.dtype)


@pytest.mark.parametrize("level", [True, False])
def test_mid360_height_is_counted_once(level):
    hits = [(1., 0., z, 5, 2) for z in (.06, .25, .4, .6, .8)]
    hits.append((.18, 0., .425, 0, 2))  # Invalid zero return before transform.
    result = project(hits, True, level)
    assert result["z"] == pytest.approx([.25, .4, .6])
    assert project(hits, False, level)["z"] == pytest.approx([.06, .25])
    assert np.array_equal(project(hits, True, level, "other_lidar"), project(hits, False, level))


def test_only_isolated_weak_returns_are_rejected():
    hits = [(1.35, 0., .45, 0, 2), (1.45, .4, .45, 1, 3),
            (.9, 0., .45, 0, 2), (1.4, -.4, .45, 2, 2),
            (1.4, -.7, .45, 0, 1), (2.4, 0., .45, 0, 2)]
    assert project(hits, True)["x"] == pytest.approx([.9, 1.4, 1.4, 2.4])
    pole = [(1.4, 0., z, 0, 2) for z in (.31, .41, .6)]
    legs = [(1.4, y, z, 1, 3) for y in (-.15, .15) for z in (.32, .38, .48, .54)]
    assert len(project(pole + legs, True)) == len(pole + legs)


@pytest.mark.parametrize("latest", [True, False])
def test_scan_forwarding_preserves_stair_gate_and_rejects_old_scans(latest):
    node = NS(config={"low_latency_inputs": latest, "sensor_timeout_s": 1.},
              get_clock=lambda: NS(now=lambda: NS(nanoseconds=10**10)),
              scan=None, stats={}, obstacles_off=False, stairs_active=Mock(return_value=False),
              obstacle_scan_pub=Mock(), clear_costmaps=[Mock()])
    node.scan_gate_tick = lambda: OutdoorExecutor.scan_gate_tick(node)

    def scan(ns):
        msg = NS(header=NS(frame_id="base_link", stamp=NS(sec=9, nanosec=ns)),
                 ranges=[1.], range_min=.5, range_max=8., angle_increment=.01)
        OutdoorExecutor.on_scan(node, msg)

    scan(500000000)
    scan(500000000)
    scan(400000000)
    assert node.obstacle_scan_pub.publish.call_count == int(latest)
    if not latest:
        node.scan_gate_tick()
    node.stairs_active.return_value = True
    scan(600000000)
    if not latest:
        node.scan_gate_tick()
    node.clear_costmaps[0].call_async.assert_called_once()
    node.obstacle_scan_pub.publish.assert_called_once()

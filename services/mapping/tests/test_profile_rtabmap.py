# SPDX-License-Identifier: MulanPSL-2.0
"""The RTAB-Map profiler's parsing and stage summary, without ROS."""
import importlib.util
import os
import struct
import sys
import tempfile
import types
import zlib
import unittest
from pathlib import Path
from unittest import mock

import yaml

ROOT = Path(__file__).resolve().parents[1]
spec = importlib.util.spec_from_file_location("profile_rtabmap", ROOT / "scripts" / "profile_rtabmap.py")
profile = importlib.util.module_from_spec(spec)
spec.loader.exec_module(profile)


def statistics(wm=5, **timing):
    """Every statistic a row needs, as RTAB-Map reports them; `timing` overrides Timing/<name>/ms."""
    stats = {f"Timing/{key}/ms": 0.0 for keys in profile.STAGES.values() for key in keys}
    stats.update({f"Timing/{key}/ms": float(value) for key, value in timing.items()})
    return {**stats, "Memory/Working_memory_size/": float(wm)}


def row(nodes, graph):
    return {"t": float(nodes), "nodes": nodes, "wm": nodes, "rss_mib": nodes, "db_mib": 1,
            "grid_cells": 4, "conversion": 1.0, "features_icp": 30.0, "loop_retrieval": 2.0,
            "graph": float(graph), "grid_update": 6.0, "publish": 0.5, "db_io": 3.0,
            "total": 40.0 + graph}


class ProfileRtabmapTest(unittest.TestCase):
    def test_a_row_sums_the_timing_statistics_into_stages(self):
        stats = statistics(wm=7, Map_optimization=700, Proximity_by_space=20, Memory_update=30, Total=900)
        got = profile.iteration_row(812, stats, {"rss_mib": 3})
        self.assertEqual((got["nodes"], got["wm"], got["rss_mib"]), (812, 7, 3))
        self.assertEqual((got["graph"], got["features_icp"], got["total"]), (720.0, 30.0, 900.0))

    def test_a_missing_statistic_is_an_error_not_a_zero(self):
        stats = statistics()
        del stats["Timing/Map_optimization/ms"]
        with self.assertRaisesRegex(KeyError, "Timing/Map_optimization/ms"):
            profile.iteration_row(1, stats, {})

    def test_replay_rows_take_the_ros_side_stages_from_the_next_iteration(self):
        ros = dict.fromkeys(profile.ROS_STAGES.values(), 0.0)
        infos = [(10.0, 5, {**statistics(), **ros}),
                 (11.0, 6, {**statistics(), **ros, "RtabmapROS/TimeUpdatingMaps/ms": 6.0})]
        # (time, RSS kB, CPU ticks, threads, database bytes, grid cells)
        rows = profile.replay_rows(infos, [(10.1, 100 * 1024, 5, 8, 1 << 20, 40)])
        self.assertEqual((rows[0]["grid_update"], rows[0]["rss_mib"], rows[0]["grid_cells"]), (6.0, 100, 40))
        self.assertNotIn("grid_update", rows[1])

    def test_cpu_per_iteration_is_the_cpu_between_the_first_and_last_iteration(self):
        ticks = os.sysconf("SC_CLK_TCK")
        # 3 s of CPU before the first iteration and after the last do not count.
        self.assertEqual(profile.cpu_ms_per_iteration(3 * ticks, 5 * ticks, 10), 200.0)
        # One sample, or two at the same iteration: nothing to divide, and no number.
        self.assertIsNone(profile.cpu_ms_per_iteration(20, 20, 0))
        self.assertIn("CPU per iteration: not measured", profile.markdown([], None))
        samples = [(0.0, "a"), (1.0, "b"), (2.0, "c")]
        self.assertEqual([s[1] for s in profile.nearest(samples, [0.2, 0.9, 1.4, 5.0])], ["a", "b", "b", "c"])

    def test_offline_rows_come_from_saved_statistics_and_the_nearest_sample(self):
        def blob(graph, wm):
            # As RTAB-Map stores it: NUL-terminated text, then three ints after the zlib stream.
            text = ";".join(f"{key}:{value}" for key, value in statistics(
                wm=wm, Map_optimization=graph, Total=graph + 5).items()).encode() + b"\0"
            return zlib.compress(text) + struct.pack("<3i", 1, len(text), 1)
        # (iterations processed, RSS kB, CPU ticks, threads, database bytes)
        samples = [(1, 100 * 1024, 5, 8, 1 << 20), (2, 300 * 1024, 9, 8, 3 << 20)]
        rows = profile.offline_rows([(10, blob(20, 9)), (12, blob(40, 10))], samples)
        self.assertEqual([(r["nodes"], r["graph"], r["total"], r["wm"]) for r in rows],
                         [(10, 20.0, 25.0, 9), (12, 40.0, 45.0, 10)])
        self.assertEqual([(r["rss_mib"], r["db_mib"]) for r in rows], [(100, 1), (300, 3)])

    def test_summary_averages_the_window_ending_at_each_checkpoint(self):
        rows = [row(n, graph=n) for n in range(1, 301)]
        del rows[-1]["publish"]  # the last iteration has no ROS-side costs
        table = {r["at"]: r for r in profile.summarize(rows)}
        self.assertEqual(sorted(k for k in table if k != "end"), [100, 250])
        self.assertAlmostEqual(table[100]["graph"], sum(range(1, 101)) / 100)
        self.assertAlmostEqual(table[250]["graph"], sum(range(51, 251)) / 200)
        self.assertEqual((table["end"]["nodes"], table["end"]["publish"]), (300, 0.5))

    def test_proc_reads_this_process(self):
        import os

        rss_kb, ticks, threads = profile._proc(os.getpid())
        self.assertGreater(rss_kb, 0)
        self.assertGreaterEqual(ticks, 0)
        self.assertGreaterEqual(threads, 1)

    def test_params_file_dump_is_unwrapped_and_rtabmap_values_quoted(self):
        with tempfile.TemporaryDirectory() as d:
            dump = Path(d) / "dump.yaml"
            dump.write_text(yaml.safe_dump({"/rtabmap": {"ros__parameters": {
                "Stereo/MinEigThreshold": 0.0001, "subscribe_scan": True, "use_sim_time": True}}}))
            text = profile._quoted_params(profile._merged_params(str(dump), ["Rtabmap/MemoryThr=150"]))
        params = yaml.safe_load(text)["/**"]["ros__parameters"]
        self.assertEqual(params["Stereo/MinEigThreshold"], "0.0001")
        self.assertEqual(params["Rtabmap/MemoryThr"], "150")
        self.assertIs(params["subscribe_scan"], True)
        self.assertNotIn("use_sim_time", params)
        self.assertIn("'150'", text)

    def test_another_node_on_the_graph_stops_the_replay_before_anything_starts(self):
        peers = {"visible": [("review_peer", "/")], "hidden": [("_review_peer", "/")],
                 "the tool's own name": [("profile_rtabmap", "/")]}
        for case, peer in peers.items():
            with self.subTest(case), tempfile.TemporaryDirectory() as tmp:
                ros, started = self.fake_ros(peer), mock.MagicMock()
                with mock.patch.dict(sys.modules, ros), mock.patch.object(profile.time, "sleep"), \
                        mock.patch.object(profile.subprocess, "Popen", started):
                    with self.assertRaisesRegex(SystemExit, "other ROS nodes share this graph"):
                        profile.run(types.SimpleNamespace(database="in.db", rate=1.0), Path(tmp), {})
                started.assert_not_called()

    @staticmethod
    def fake_ros(peers):
        """rclpy and the message modules run() imports; the graph holds the node run() creates and `peers`."""
        def create_node(name):
            node = mock.MagicMock()
            node.get_name.return_value, node.get_namespace.return_value = name, "/"
            node.get_node_names_and_namespaces.return_value = [(name, "/"), *peers]
            return node
        modules = {name: types.ModuleType(name) for name in (
            "rclpy", "rclpy.qos", "nav_msgs", "nav_msgs.msg", "rtabmap_msgs", "rtabmap_msgs.msg")}
        modules["rclpy"].init, modules["rclpy"].shutdown, modules["rclpy"].create_node = (
            lambda: None, lambda: None, create_node)
        modules["rclpy.qos"].DurabilityPolicy = modules["rclpy.qos"].QoSProfile = \
            modules["rclpy.qos"].ReliabilityPolicy = mock.MagicMock()
        modules["nav_msgs.msg"].OccupancyGrid = modules["rtabmap_msgs.msg"].Info = object
        return modules


if __name__ == "__main__":
    unittest.main()

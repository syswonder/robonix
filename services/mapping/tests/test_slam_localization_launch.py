"""Localization executable selection without ROS nodes or robot connections."""
import importlib.util
import os
from pathlib import Path
import tempfile
import unittest
from unittest.mock import patch

PATH = Path(__file__).resolve().parents[1] / "launch/slam_toolbox_localization.launch.py"
spec = importlib.util.spec_from_file_location("mapping_localization_launch_test", PATH)
launch = importlib.util.module_from_spec(spec)
spec.loader.exec_module(launch)


class LocalizationLaunchTests(unittest.TestCase):
    def executable(self, root, relative):
        path = Path(root) / relative
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_text("#!/bin/false\n")
        path.chmod(0o700)
        return path

    def test_default_uses_package_rotation_fix_and_preserves_parameters(self):
        with tempfile.TemporaryDirectory() as root:
            binary = self.executable(root, "rbnx-build/slam-graph-tool/map_slam_localization_node")
            with patch.dict(os.environ, {"MAPPING_SLAM_LOCALIZATION_EXECUTABLE": ""}), patch.object(launch, "_PKG_DIR", root), patch.object(launch, "Node", side_effect=lambda **kw: kw):
                params = {"minimum_travel_heading": .15, "base_frame": "robot_base", "map_start_pose": [1., 2., .3]}
                node = launch._localization_node(params)
                self.assertEqual(node["executable"], str(binary))
                self.assertIs(node["parameters"][0], params)
                self.assertEqual(node["name"], "slam_toolbox")

    def test_missing_default_fails_before_process_creation(self):
        with tempfile.TemporaryDirectory() as root:
            with patch.dict(os.environ, {"MAPPING_SLAM_LOCALIZATION_EXECUTABLE": ""}), patch.object(launch, "_PKG_DIR", root), patch.object(launch, "Node") as node:
                with self.assertRaisesRegex(RuntimeError, "build_slam_graph_tool"):
                    launch._localization_node({})
                node.assert_not_called()

    def test_legacy_deployment_override_cannot_replace_package_fix(self):
        with tempfile.TemporaryDirectory() as root:
            binary = self.executable(root, "rbnx-build/slam-graph-tool/map_slam_localization_node")
            with patch.dict(os.environ, {"MAPPING_SLAM_LOCALIZATION_EXECUTABLE": "/missing/legacy-node"}), patch.object(launch, "_PKG_DIR", root), patch.object(launch, "Node", side_effect=lambda **kw: kw):
                self.assertEqual(launch._localization_node({})["executable"], str(binary))

    def test_non_executable_default_is_rejected(self):
        with tempfile.TemporaryDirectory() as root:
            binary = self.executable(root, "rbnx-build/slam-graph-tool/map_slam_localization_node")
            binary.chmod(0o600)
            with patch.dict(os.environ, {"MAPPING_SLAM_LOCALIZATION_EXECUTABLE": ""}), patch.object(launch, "_PKG_DIR", root), patch.object(launch, "Node") as node:
                with self.assertRaisesRegex(RuntimeError, "build_slam_graph_tool"):
                    launch._localization_node({})
                node.assert_not_called()


class SavedGraphMappingLaunchTests(unittest.TestCase):
    def setUp(self):
        self.mapping = launch._mapping_launch_module()
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.root = Path(self.temp.name)
        patcher = patch.object(self.mapping, "_PKG_DIR", str(self.root))
        patcher.start()
        self.addCleanup(patcher.stop)

    def library(self, name):
        path = self.root / "rbnx-build/slam-graph-tool" / name
        path.parent.mkdir(parents=True, exist_ok=True)
        path.write_bytes(b"launch-only fixture")
        return path

    def test_fresh_mapping_has_no_chain_adapter(self):
        self.assertEqual(self.mapping.mapping_process_environment(False, ""), {})

    def test_saved_graph_requires_package_adapter(self):
        with self.assertRaisesRegex(RuntimeError, "build"):
            self.mapping.mapping_process_environment(False, "/saved/posegraph")
        library = self.library("libslam_sparse_chains.so")
        with patch.dict(os.environ, {"LD_PRELOAD": ""}):
            self.assertEqual(self.mapping.mapping_process_environment(False, "/saved/posegraph"),
                             {"LD_PRELOAD": str(library)})

    def test_regional_mapping_retains_its_empty_reference_policy(self):
        region = self.library("libslam_rebuild_matching.so")
        self.library("libslam_sparse_chains.so")
        with patch.dict(os.environ, {"LD_PRELOAD": ""}):
            self.assertEqual(self.mapping.mapping_process_environment(True, "/saved/posegraph"),
                             {"LD_PRELOAD": str(region)})

    def test_existing_preload_is_preserved_without_mutating_parent(self):
        library = self.library("libslam_sparse_chains.so")
        with patch.dict(os.environ, {"LD_PRELOAD": "/other/library.so"}):
            self.assertEqual(self.mapping.mapping_process_environment(False, "/saved/posegraph"),
                             {"LD_PRELOAD": str(library) + ":/other/library.so"})
            self.assertEqual(os.environ["LD_PRELOAD"], "/other/library.so")

    def test_missing_mapping_node_requires_build(self):
        with self.assertRaisesRegex(RuntimeError, "build_slam_graph_tool"):
            self.mapping.mapping_executable()

    def test_only_slam_node_receives_adapter(self):
        binary = self.library("map_slam_mapping_node")
        binary.chmod(0o755)
        library = self.library("libslam_sparse_chains.so")
        values = dict(scan_topic="/scan", map_cloud_topic="/robonix/map/cloud", base_frame="base_link", odom_frame="odom",
                      map_frame="map", use_sim_time="false", map_mode="mapping",
                      resolution=".05", max_laser_range="12", minimum_travel_distance=".1",
                      minimum_travel_heading=".1", scan_buffer_size="30", loop_search_maximum_distance="2.5",
                      map_file_name="/saved/posegraph", start_x="0", start_y="0", start_yaw="0",
                      anchor_odom_x="0", anchor_odom_y="0", anchor_odom_yaw="0", sensor_signature="",
                      scan_height_guard_enabled="false", regional_rebuild="false")
        class Value:
            def __init__(self, name): self.name = name
            def perform(self, _): return values[self.name]
        with patch.object(self.mapping, "LaunchConfiguration", Value), \
             patch.object(self.mapping, "Node", side_effect=lambda **kw: dict(kind="node", **kw)), \
             patch.object(self.mapping, "ExecuteProcess", side_effect=lambda **kw: dict(kind="process", **kw)), \
             patch.dict(os.environ, {"LD_PRELOAD": ""}):
            actions = self.mapping._launch_setup(None)
        nodes = [a for a in actions if a["kind"] == "node"]
        self.assertEqual(len(nodes), 1)
        self.assertEqual(nodes[0]["executable"], str(binary))
        self.assertEqual(nodes[0]["parameters"][0]["minimum_travel_heading"], .1)
        self.assertEqual(nodes[0]["additional_env"], {"LD_PRELOAD": str(library)})
        for helper in (a for a in actions if a["kind"] == "process"):
            self.assertNotIn("additional_env", helper)

    def test_slam_toolbox_defaults_preserved_and_optional_overrides_applied(self):
        defaults = self.mapping.slam_toolbox_params(
            scan_topic="/scan", base_frame="base_link", odom_frame="odom",
            map_frame="map", use_sim_time=False, mode="mapping",
            resolution=0.05, max_laser_range=12.0, travel_distance=0.1,
            travel_heading=0.1, scan_buffer=30, loop_distance=2.5)
        self.assertEqual(defaults["loop_match_minimum_response_coarse"], 0.4)
        self.assertEqual(defaults["loop_match_minimum_response_fine"], 0.5)
        self.assertEqual(defaults["loop_match_maximum_variance_coarse"], 2.0)
        for opt_key in ("loop_search_space_dimension", "use_response_expansion",
                        "minimum_distance_penalty", "ceres_loss_function"):
            self.assertNotIn(opt_key, defaults)

        tuned = self.mapping.slam_toolbox_params(
            scan_topic="/scan", base_frame="base_link", odom_frame="odom",
            map_frame="map", use_sim_time=True, mode="mapping",
            resolution=0.05, max_laser_range=6.0, travel_distance=0.1,
            travel_heading=0.1, scan_buffer=30, loop_distance=2.5,
            loop_search_space=2.0, loop_response_coarse=0.65,
            loop_response_fine=0.65, loop_max_variance_coarse=0.4,
            use_response_expansion=False, min_distance_penalty=0.5,
            ceres_loss_function="HuberLoss")
        self.assertEqual(tuned["max_laser_range"], 6.0)
        self.assertEqual(tuned["loop_search_space_dimension"], 2.0)
        self.assertEqual(tuned["loop_match_minimum_response_coarse"], 0.65)
        self.assertEqual(tuned["loop_match_minimum_response_fine"], 0.65)
        self.assertEqual(tuned["loop_match_maximum_variance_coarse"], 0.4)
        self.assertFalse(tuned["use_response_expansion"])
        self.assertEqual(tuned["minimum_distance_penalty"], 0.5)
        self.assertEqual(tuned["ceres_loss_function"], "HuberLoss")

import importlib.util
import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from types import SimpleNamespace


ROOT = Path(__file__).resolve().parents[1]


def load_profiles():
    spec = importlib.util.spec_from_file_location(
        "rtabmap_profiles", ROOT / "src" / "mapping_rbnx" / "profiles.py"
    )
    module = importlib.util.module_from_spec(spec)
    spec.loader.exec_module(module)
    return module


class RtabmapConfigurationTest(unittest.TestCase):
    def test_scan_converter_is_a_supported_laserscan_provider(self):
        source = (ROOT / "src/mapping_rbnx/atlas_bridge.py").read_text()
        self.assertIn(
            '("scan_converter", "robonix/service/lidar/scan_converter/scan", "scan_topic")',
            source,
        )
        self.assertIn(
            '"sensor_providers.lidar2d and scan_converter are mutually exclusive"',
            source,
        )

    def test_docker_start_mounts_manifest_directory_read_only(self):
        bash_major = int(
            subprocess.run(
                ["bash", "-c", "printf %s ${BASH_VERSINFO[0]}"],
                check=True,
                capture_output=True,
                text=True,
            ).stdout
        )
        if bash_major < 4:
            self.skipTest("provider Docker wrapper requires Bash 4 or newer")
        with tempfile.TemporaryDirectory() as directory:
            root = Path(directory)
            package = root / "package"
            deploy = root / "robot deploy"
            fake_bin = root / "bin"
            staging = package / "rbnx-build" / "proto-staging"
            staging.mkdir(parents=True)
            (staging / "map.proto").touch()
            (root / "atlas.proto").touch()
            deploy.mkdir()
            fake_bin.mkdir()
            docker_args = root / "docker.args"
            docker = fake_bin / "docker"
            docker.write_text(
                '#!/usr/bin/env bash\n'
                'if [[ "${1:-}" == run ]]; then\n'
                '  printf "%s\\n" "$@" > "$DOCKER_ARGS_FILE"\n'
                "fi\n",
                encoding="utf-8",
            )
            docker.chmod(0o755)
            rbnx = fake_bin / "rbnx"
            rbnx.write_text(
                '#!/usr/bin/env bash\n'
                'if [[ "$2" == runtime-proto ]]; then echo "$RUNTIME_PROTO_DIR"; '
                'else echo /tmp/robonix-api; fi\n'
            )
            rbnx.chmod(0o755)
            env = os.environ.copy()
            env.update(
                {
                    "PATH": f"{fake_bin}:/usr/bin:/bin",
                    "RUNTIME_PROTO_DIR": str(root),
                    "DOCKER_ARGS_FILE": str(docker_args),
                    "RBNX_PACKAGE_ROOT": str(package),
                    "RBNX_INVOCATION_CWD": str(deploy),
                    "ROBONIX_MAPPING_FORCE": "docker",
                    "DISPLAY": "",
                }
            )
            subprocess.run(
                ["bash", str(ROOT / "scripts" / "start.sh")],
                check=True,
                env=env,
                capture_output=True,
                text=True,
            )
            args = docker_args.read_text(encoding="utf-8").splitlines()
            self.assertIn(f"RBNX_INVOCATION_CWD={deploy}", args)
            self.assertIn(f"{deploy}:{deploy}:ro", args)

    def test_legacy_profile_remains_compatible(self):
        profiles = load_profiles()
        values = profiles.resolve_rtabmap_overrides({}, "ranger_mini_v3")
        self.assertEqual(values["Grid/FootprintLength"], 0.84)
        self.assertEqual(values["Rtabmap/DetectionRate"], 5.0)

    def test_unknown_legacy_profile_fails(self):
        profiles = load_profiles()
        with self.assertRaisesRegex(RuntimeError, "unknown legacy rtabmap_profile"):
            profiles.resolve_rtabmap_overrides({}, "unknown_robot")

    def test_single_provider_can_be_selected_implicitly(self):
        profiles = load_profiles()
        record = SimpleNamespace(provider_id="mid360_lidar")
        self.assertIs(
            profiles.choose_provider_record([record], "", "lidar3d"), record
        )

    def test_multiple_providers_require_explicit_id(self):
        profiles = load_profiles()
        records = [
            SimpleNamespace(provider_id="front_lidar"),
            SimpleNamespace(provider_id="rear_lidar"),
        ]
        with self.assertRaisesRegex(RuntimeError, "multiple Atlas providers"):
            profiles.choose_provider_record(records, "", "lidar3d")

    def test_provider_bindings_are_the_sensor_enablement_source(self):
        source = (ROOT / "src" / "mapping_rbnx" / "atlas_bridge.py").read_text()
        self.assertIn('providers = cfg.get("sensor_providers")', source)
        self.assertIn("return {key: key in providers", source)
        self.assertIn("config.sensors is deprecated", source)

    def test_deployment_overrides_are_preserved(self):
        profiles = load_profiles()
        values = profiles.resolve_rtabmap_overrides(
            {"Rtabmap/DetectionRate": 2.0, "Grid/RangeMin": 0.20},
        )
        self.assertEqual(values["Rtabmap/DetectionRate"], 2.0)
        self.assertEqual(values["Grid/RangeMin"], 0.20)

    def test_deploy_params_file_is_relative_to_manifest_and_inline_wins(self):
        profiles = load_profiles()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config" / "rtabmap.yaml"
            path.parent.mkdir()
            path.write_text(
                "Rtabmap/DetectionRate: 2.0\nGrid/RangeMin: 0.25\n",
                encoding="utf-8",
            )
            old = os.environ.get("RBNX_INVOCATION_CWD")
            os.environ["RBNX_INVOCATION_CWD"] = directory
            try:
                values = profiles.resolve_rtabmap_overrides(
                    {"Rtabmap/DetectionRate": 3.0},
                    params_file="config/rtabmap.yaml",
                )
            finally:
                if old is None:
                    os.environ.pop("RBNX_INVOCATION_CWD", None)
                else:
                    os.environ["RBNX_INVOCATION_CWD"] = old
        self.assertEqual(values["Rtabmap/DetectionRate"], 3.0)
        self.assertEqual(values["Grid/RangeMin"], 0.25)

    def test_missing_deploy_params_file_fails_loudly(self):
        profiles = load_profiles()
        with self.assertRaisesRegex(RuntimeError, "params_file not found"):
            profiles.resolve_rtabmap_overrides({}, params_file="missing.yaml")

    def test_nested_deployment_override_is_rejected(self):
        profiles = load_profiles()
        with self.assertRaisesRegex(RuntimeError, "must be a scalar"):
            profiles.resolve_rtabmap_overrides({"nested": {"value": 1}})

    def test_upstream_file_is_a_template_not_a_runtime_default(self):
        text = (ROOT / "config" / "rtabmap_params.template.yaml").read_text()
        self.assertIn("Rtabmap/DetectionRate: 1.0", text)
        self.assertNotIn("Grid/FootprintLength", text)
        self.assertNotIn("Grid/FootprintWidth", text)
        launch = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        self.assertNotIn("rtabmap_params.template.yaml", launch)
        self.assertNotIn("_load_default_rtabmap_params", launch)

    def test_config_spec_documents_deploy_owned_file(self):
        text = (ROOT / "config.spec").read_text()
        self.assertIn("config/rtabmap_params.template.yaml", text)
        self.assertIn("never loaded at runtime", text)
        self.assertIn("sensor_providers:", text)

    def test_occupancy_source_is_policy_not_sensor_inference(self):
        profiles = load_profiles()
        values = profiles.resolve_occupancy_sources(
            ["lidar"], {"lidar", "depth"}
        )
        self.assertEqual(values["Grid/Sensor"], 0)
        self.assertIs(values["Grid/FromDepth"], False)

    def test_explicit_lidar_and_depth_fusion(self):
        profiles = load_profiles()
        values = profiles.resolve_occupancy_sources(
            ["lidar", "depth"], {"lidar", "depth"}
        )
        self.assertEqual(values["Grid/Sensor"], 2)
        self.assertIs(values["Grid/FromDepth"], True)

    def test_missing_requested_source_fails_loudly(self):
        profiles = load_profiles()
        with self.assertRaisesRegex(RuntimeError, "not resolved from Atlas"):
            profiles.resolve_occupancy_sources(["depth"], {"lidar"})

    def test_explicit_inputs_drop_rgbd_without_hiding_atlas_capabilities(self):
        profiles = load_profiles()
        resolved = {
            "lidar_topic": "/scanner/cloud",
            "rgb_topic": "/camera/color",
            "depth_topic": "/camera/depth",
            "odom_topic": "/odom",
            "imu_topic": "/imu",
        }
        selected = profiles.select_rtabmap_inputs(["lidar", "odom"], resolved)
        self.assertEqual(
            selected,
            {"lidar_topic": "/scanner/cloud", "odom_topic": "/odom"},
        )

    def test_explicit_imu_input_is_preserved(self):
        profiles = load_profiles()
        selected = profiles.select_rtabmap_inputs(
            ["lidar", "imu"],
            {"lidar_topic": "/scanner/cloud", "imu_topic": "/livox/imu"},
        )
        self.assertEqual(
            selected,
            {"lidar_topic": "/scanner/cloud", "imu_topic": "/livox/imu"},
        )

    def test_visual_fusion_keeps_lidar_rgbd_and_external_odom(self):
        profiles = load_profiles()
        selected = profiles.select_rtabmap_inputs(
            ["lidar", "rgbd", "odom"],
            {
                "lidar_topic": "/scanner/cloud",
                "rgb_topic": "/camera/color/image_raw",
                "depth_topic": "/camera/aligned_depth/image_raw",
                "odom_topic": "/odom",
            },
        )
        self.assertEqual(
            selected,
            {
                "lidar_topic": "/scanner/cloud",
                "rgb_topic": "/camera/color/image_raw",
                "depth_topic": "/camera/aligned_depth/image_raw",
                "odom_topic": "/odom",
            },
        )

    def test_external_odom_keeps_its_original_capability_owner(self):
        source = (ROOT / "src" / "mapping_rbnx" / "atlas_bridge.py").read_text()
        self.assertIn(
            'contract_id == "robonix/service/map/odom" and resolved.get("odom_topic")',
            source,
        )
        self.assertIn("external odom remains owned by its provider", source)

    def test_occupancy_grid_declares_transient_local_qos(self):
        source = (ROOT / "src" / "mapping_rbnx" / "atlas_bridge.py").read_text()
        self.assertIn(
            'contract_id == "robonix/service/map/occupancy_grid"',
            source,
        )
        self.assertIn('mapping.declare_ros2_topic(contract_id, topic, qos=output_qos)', source)
        self.assertIn('"transient_local"', source)

    def test_external_odom_uses_canonical_tf_mode(self):
        source = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        self.assertIn(
            'rtabmap_odom_frame = "" if navigation_odom_bridge else odom_frame',
            source,
        )
        self.assertEqual(
            source.count('"odom_frame_id": rtabmap_odom_frame'), 2
        )
        self.assertIn('"odom_sensor_sync": navigation_odom_bridge', source)
        self.assertIn('rtabmap_remappings.append(("odom", odom_topic))', source)

    def test_raw_livox_imu_is_filtered_before_icp(self):
        source = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        self.assertIn('package="imu_filter_madgwick"', source)
        self.assertIn('(\"imu/data_raw\", imu_topic)', source)
        self.assertIn('(\"imu\", filtered_imu_topic)', source)

    def test_icp_motion_limits_are_forwarded_to_internal_odometry(self):
        profiles = load_profiles()
        selected = profiles.select_icp_odometry_overrides(
            {
                "Icp/MaxTranslation": "0.25",
                "Odom/GuessMotion": "false",
                "Reg/Force3DoF": "false",
                "Grid/RangeMax": "10.0",
                "deskewing": False,
                "unknown_native": True,
            },
            {"deskewing", "publish_tf"},
        )
        self.assertEqual(
            selected,
            {
                "Icp/MaxTranslation": "0.25",
                "Odom/GuessMotion": "false",
                "Reg/Force3DoF": "false",
                "deskewing": False,
            },
        )

    def test_deploy_override_normalization_preserves_native_ros_types(self):
        profiles = load_profiles()
        normalized = profiles.normalize_rtabmap_overrides(
            {
                "Icp/PointToPlane": False,
                "Grid/RangeMin": 0.25,
                "deskewing": False,
                "queue_size": 20,
            }
        )
        self.assertEqual(normalized["Icp/PointToPlane"], "false")
        self.assertEqual(normalized["Grid/RangeMin"], "0.25")
        self.assertIs(normalized["deskewing"], False)
        self.assertEqual(normalized["queue_size"], 20)

    def test_icp_odometry_defaults_are_applied_before_deploy_overrides(self):
        source = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        default = source.index('"Icp/MaxCorrespondenceDistance": "1.0"')
        merge = source.index("icp_odom_params.update(", default)
        node = source.index("executable=\"icp_odometry\"", merge)
        self.assertLess(default, merge)
        self.assertLess(merge, node)

    def test_only_icp_compatible_overrides_are_merged_into_icp_parameters(self):
        source = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        self.assertIn("select_icp_odometry_overrides(", source)
        self.assertIn("set(icp_odom_params)", source)

    def test_publish_null_when_lost_keeps_native_boolean_type(self):
        source = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        self.assertIn('"publish_null_when_lost": True', source)
        self.assertIn('overrides["publish_null_when_lost"], bool', source)
        self.assertIn(
            "normalize_rtabmap_overrides(overrides)", source
        )

    def test_navigation_odom_bridge_is_opt_in_and_keeps_legacy_defaults(self):
        launch = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        self.assertIn(
            'DeclareLaunchArgument("navigation_odom_bridge", default_value="false")',
            launch,
        )
        self.assertIn(
            '"/rtabmap/odom_icp" if navigation_odom_bridge else "/rtabmap/odom"',
            launch,
        )
        self.assertIn('"publish_tf": not navigation_odom_bridge', launch)
        self.assertIn(
            'rtabmap_odom_frame = "" if navigation_odom_bridge else odom_frame',
            launch,
        )
        self.assertIn('"publish_tf": True', launch)
        self.assertIn('"odom_sensor_sync": navigation_odom_bridge', launch)
        self.assertIn(
            'if navigation_odom_bridge\n        else "/initialpose"', launch
        )
        self.assertIn(
            '"-p", "initialpose_topic:=/initialpose"', launch
        )
        self.assertNotIn("icp_reset_service", launch)
        bridge_source = (
            ROOT / "src" / "mapping_rbnx" / "map_to_odom_bridge.py"
        ).read_text()
        self.assertNotIn("ResetPose", bridge_source)

    def test_navigation_odom_bridge_config_reaches_launch(self):
        bridge = (ROOT / "src" / "mapping_rbnx" / "atlas_bridge.py").read_text()
        engine = (ROOT / "scripts" / "start_engine.sh").read_text()
        self.assertIn('"navigation_odom_bridge"', bridge)
        self.assertIn('navigation_odom_bridge:="$NAV_ODOM_BRIDGE"', engine)
        self.assertIn('navigation_odom_topic:="$NAV_ODOM_TOPIC"', engine)
        self.assertIn('navigation_odom_frame:="$NAV_ODOM_FRAME"', engine)

    def test_rgbd_only_profile_starts_visual_odometry(self):
        source = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        self.assertIn("elif not have_odom and have_rgbd:", source)
        self.assertIn('executable="rgbd_odometry"', source)
        self.assertIn('(\"rgb/image\", rgb_topic)', source)
        self.assertIn('(\"depth/image\", depth_topic)', source)
        self.assertIn(
            "elif have_scan or have_scan_cloud or have_rgbd:", source
        )

    def test_requested_rtabmap_input_must_resolve(self):
        profiles = load_profiles()
        with self.assertRaisesRegex(RuntimeError, "rgbd input.*not resolved"):
            profiles.select_rtabmap_inputs(
                ["lidar", "rgbd"], {"lidar_topic": "/scanner/cloud"}
            )

    def test_rtabmap_or_odometry_exit_terminates_the_mapping_launch(self):
        source = (ROOT / "launch" / "rtabmap_2d.launch.py").read_text()
        self.assertIn("OnProcessExit(target_action=node, on_exit=[EmitEvent(event=Shutdown(", source)
        for node in ("rtabmap_node", "icp_odom", "rgbd_odom"):
            self.assertIn(f"_shutdown_on_exit({node}, ", source)

    def test_payload_profile_full_is_a_noop(self):
        profiles = load_profiles()
        inline = {"Grid/RangeMin": 0.20}
        self.assertEqual(
            profiles.resolve_rtabmap_overrides(
                inline, payload_profile="full"
            ),
            inline,
        )
        self.assertEqual(profiles.resolve_rtabmap_overrides(inline), inline)

    def test_payload_profile_lean_applies_all_keys(self):
        profiles = load_profiles()
        values = profiles.resolve_rtabmap_overrides(
            {}, payload_profile="lean"
        )
        self.assertEqual(
            values,
            {
                "Mem/ImageKept": False,
                "Mem/BinDataKept": False,
                "Mem/RawDescriptorsKept": False,
                "Kp/MaxFeatures": 300,
            },
        )

    def test_payload_profile_lean_overrides_params_file(self):
        profiles = load_profiles()
        with tempfile.TemporaryDirectory() as directory:
            path = Path(directory) / "config" / "rtabmap.yaml"
            path.parent.mkdir()
            path.write_text(
                "Grid/RangeMin: 0.25\n"
                "Mem/BinDataKept: true\n"
                "Kp/MaxFeatures: 500\n",
                encoding="utf-8",
            )
            old = os.environ.get("RBNX_INVOCATION_CWD")
            os.environ["RBNX_INVOCATION_CWD"] = directory
            try:
                values = profiles.resolve_rtabmap_overrides(
                    {},
                    params_file="config/rtabmap.yaml",
                    payload_profile="lean",
                )
            finally:
                if old is None:
                    os.environ.pop("RBNX_INVOCATION_CWD", None)
                else:
                    os.environ["RBNX_INVOCATION_CWD"] = old
        self.assertEqual(values["Grid/RangeMin"], 0.25)
        self.assertIs(values["Mem/BinDataKept"], False)
        self.assertEqual(values["Kp/MaxFeatures"], 300)

    def test_inline_override_wins_over_payload_profile(self):
        profiles = load_profiles()
        values = profiles.resolve_rtabmap_overrides(
            {"Kp/MaxFeatures": 400}, payload_profile="lean"
        )
        self.assertEqual(values["Kp/MaxFeatures"], 400)
        self.assertIs(values["Mem/BinDataKept"], False)

    def test_inline_restores_bin_data_for_incremental(self):
        profiles = load_profiles()
        values = profiles.resolve_rtabmap_overrides(
            {"Mem/BinDataKept": True}, payload_profile="lean"
        )
        self.assertIs(values["Mem/BinDataKept"], True)
        self.assertIs(values["Mem/RawDescriptorsKept"], False)

    def test_unknown_payload_profile_fails_loudly(self):
        profiles = load_profiles()
        with self.assertRaisesRegex(RuntimeError, "unknown payload_profile"):
            profiles.resolve_rtabmap_overrides(
                {}, payload_profile="lean-grid"
            )

    def test_atlas_bridge_passes_payload_profile(self):
        source = (ROOT / "src" / "mapping_rbnx" / "atlas_bridge.py").read_text()
        self.assertIn(
            'payload_profile = cfg.get("payload_profile")', source
        )
        self.assertIn(
            "raw, legacy_profile, params_file, payload_profile", source
        )

    def test_config_spec_documents_payload_profile(self):
        text = (ROOT / "config.spec").read_text()
        self.assertIn("payload_profile:", text)
        self.assertIn("enum: [full, lean]", text)
        self.assertIn("Mem/BinDataKept=true", text)


if __name__ == "__main__":
    unittest.main()

from pathlib import Path
import re
import unittest
import xml.etree.ElementTree as ET

import yaml


ROOT = Path(__file__).resolve().parents[1]
CONFIG = ROOT / "deploy/local/config"
MANIFESTS = ("robonix_manifest.yaml", "deploy/local/robonix_manifest.yaml")


def load_yaml(relative_path: str | Path) -> dict:
    with (ROOT / relative_path).open(encoding="utf-8") as stream:
        return yaml.safe_load(stream)


def _iter_sim_time_values(node: object, path: str = ""):
    if isinstance(node, dict):
        for key, value in node.items():
            current = f"{path}.{key}" if path else str(key)
            if key == "use_sim_time":
                yield current, value
            else:
                yield from _iter_sim_time_values(value, current)
    elif isinstance(node, list):
        for index, item in enumerate(node):
            yield from _iter_sim_time_values(item, f"{path}[{index}]")


class V12ManifestAdaptationTest(unittest.TestCase):
    def test_manifests_configure_client_gateway_for_minecraft_mod(self) -> None:
        for manifest_name in MANIFESTS:
            with self.subTest(manifest=manifest_name):
                manifest = load_yaml(manifest_name)
                self.assertEqual(manifest["catalog"]["version"], "0.2.0")
                gateway = next(
                    entry
                    for entry in manifest["service"]
                    if entry["name"] == "client_gateway"
                )
                config = gateway["config"]
                self.assertEqual(
                    config["controllers"]["minecraft_mod"],
                    {
                        "linear_x_max_mps": 0.15,
                        "linear_y_max_mps": 0.0,
                        "angular_z_max_rad_s": 0.4,
                    },
                )
                self.assertEqual(
                    config["move_limits"]["minecraft_mod"],
                    {
                        "forward_m": 0.1,
                        "rotate_deg": 10.0,
                    },
                )
                self.assertIn(
                    {
                        "owner_id": "minecraft_mod",
                        "name": "viewer",
                        "provider_id": "minecraft_mod",
                        "title": "Minecraft RGB-D",
                        "kind": "http",
                        "upstream_url": "http://127.0.0.1:8765/",
                    },
                    config["fixed_links"],
                )

    def test_deployments_use_monorepo_packages(self) -> None:
        expected = {
            "primitive": {
                "minecraft_mod": "robots/syswonder-minecraft-bot/primitives/minecraft_bot",
            },
            "service": {
                "mapping": "services/mapping",
                "nav2": "services/navigation",
                "client_gateway": "services/client_gateway",
            },
            "skill": {"explore": "skills/explore"},
        }
        default = load_yaml("robonix_manifest.yaml")
        primitive = default["primitive"][0]["config"]
        self.assertEqual(primitive["intrinsics_topic"], "/minecraft/camera/camera_info")
        self.assertEqual(primitive["cmd_vel_topic"], "/cmd_vel")
        for section, paths in expected.items():
            entries = default[section]
            self.assertEqual([e["name"] for e in entries], list(paths))
            for entry in entries:
                self.assertNotIn("url", entry)
                self.assertNotIn("branch", entry)
                self.assertEqual(
                    entry["path"], "${ROBONIX_SOURCE_PATH}/" + paths[entry["name"]]
                )

    def test_use_sim_time_is_consistent_across_manifests_and_nav2(self) -> None:
        for manifest_name in MANIFESTS:
            with self.subTest(manifest=manifest_name):
                manifest = load_yaml(manifest_name)
                primitive = next(
                    e for e in manifest["primitive"] if e["name"] == "minecraft_mod"
                )
                services = {e["name"]: e for e in manifest["service"]}
                self.assertIs(primitive["config"]["use_sim_time"], True)
                self.assertIs(services["mapping"]["config"]["use_sim_time"], True)
                self.assertIs(services["nav2"]["config"]["use_sim_time"], True)

        nav2_params = load_yaml(CONFIG / "nav2_params.minecraft.yaml")
        sim_times = list(_iter_sim_time_values(nav2_params))
        self.assertTrue(sim_times)
        for path, value in sim_times:
            with self.subTest(nav2_param=path):
                self.assertIs(value, True)

    def test_env_example_defines_robonix_source_path(self) -> None:
        env_text = (ROOT / ".env.example").read_text(encoding="utf-8")
        self.assertIn("ROBONIX_SOURCE_PATH=", env_text)

    def test_repo_configs_avoid_hardcoded_local_environment_and_save_paths(self) -> None:
        for manifest_name in MANIFESTS:
            with self.subTest(manifest=manifest_name):
                manifest = load_yaml(manifest_name)
                env = manifest.get("env", {})
                self.assertNotIn("ROS_DISTRO", env)
                self.assertNotIn("RBNX_MINECRAFT_ROS_SETUP", env)

        scan_paths = [
            *(ROOT / name for name in MANIFESTS),
            ROOT / "soma.yaml",
            ROOT / ".env.example",
            *sorted(p for p in CONFIG.iterdir() if p.is_file()),
        ]
        forbidden = ("54090", "/home/", ".local.json", "elevator\u2014impl")
        for path in scan_paths:
            text = path.read_text(encoding="utf-8")
            for marker in forbidden:
                with self.subTest(file=path.name, marker=marker):
                    self.assertNotIn(marker, text)

    def test_deployment_names(self) -> None:
        self.assertEqual(
            load_yaml("robonix_manifest.yaml")["name"], "robonix-minecraft-bot-deploy"
        )
        self.assertEqual(
            load_yaml("deploy/local/robonix_manifest.yaml")["name"],
            "robonix-minecraft-bot-local-deploy",
        )

    def test_local_and_default_share_configuration(self) -> None:
        deployments = []
        for name in MANIFESTS:
            directory = (ROOT / name).parent
            manifest = load_yaml(name)
            soma = manifest["system"]["soma"]
            soma_path = (directory / soma["robot_yaml"]).resolve(strict=True)
            self.assertEqual(soma_path, ROOT / "soma.yaml")
            soma["robot_yaml"] = soma_path
            urdf = load_yaml(soma_path)["urdf"]["path"]
            self.assertEqual(
                (soma_path.parent / urdf).resolve(strict=True), ROOT / "minecraft_player.urdf"
            )
            services = {e["name"]: e["config"] for e in manifest["service"]}
            for service, key, filename in (
                ("mapping", "params_file", "rtabmap_params.minecraft.yaml"),
                ("nav2", "params_file", "nav2_params.minecraft.yaml"),
                ("nav2", "bt_xml_file", "navigate_to_pose.minecraft.xml"),
            ):
                config = services[service]
                config[key] = (directory / config[key]).resolve(strict=True)
                self.assertTrue(config[key].is_relative_to(directory))
                self.assertEqual(config[key], CONFIG / filename)
            manifest.pop("name")
            deployments.append(manifest)
        self.assertEqual(*deployments)

    def test_nav2_params_tokens_frames_heights_and_dwb_limits(self) -> None:
        expected_tokens = {
            "__ROBONIX_MAP_TOPIC__",
            "__ROBONIX_ODOM_TOPIC__",
            "__ROBONIX_SCAN_TOPIC__",
            "__ROBONIX_FOOTPRINT__",
            "__ROBONIX_BT_XML__",
        }
        params = load_yaml(CONFIG / "nav2_params.minecraft.yaml")
        text = str(params)
        found_tokens = set(re.findall(r"__ROBONIX_[A-Z0-9_]+__", text))
        self.assertEqual(found_tokens, expected_tokens)

        manifest = load_yaml("robonix_manifest.yaml")
        mapping_cfg = next(
            e for e in manifest["service"] if e["name"] == "mapping"
        )["config"]
        soma = load_yaml("soma.yaml")
        urdf_root = ET.parse(ROOT / "minecraft_player.urdf").getroot()
        urdf_links = {link.attrib["name"] for link in urdf_root.findall("link")}

        bt_nav = params["bt_navigator"]["ros__parameters"]
        behavior = params["behavior_server"]["ros__parameters"]
        local = params["local_costmap"]["local_costmap"]["ros__parameters"]
        global_ = params["global_costmap"]["global_costmap"]["ros__parameters"]
        follow_path = params["controller_server"]["ros__parameters"]["FollowPath"]

        base_frame = "minecraft_view_base"
        odom_frame = "minecraft_odom"
        self.assertEqual(soma["urdf"]["root_link"], base_frame)
        self.assertEqual(soma["robot"]["footprint"]["base_frame"], base_frame)
        self.assertIn(base_frame, urdf_links)
        self.assertEqual(mapping_cfg["base_frame"], base_frame)
        self.assertEqual(mapping_cfg["odom_frame"], odom_frame)
        self.assertEqual(bt_nav["robot_base_frame"], base_frame)
        self.assertEqual(bt_nav["global_frame"], "map")
        self.assertEqual(behavior["robot_base_frame"], base_frame)
        self.assertEqual(behavior["global_frame"], odom_frame)
        self.assertEqual(local["global_frame"], odom_frame)
        self.assertEqual(global_["global_frame"], "map")
        self.assertEqual(local["robot_base_frame"], base_frame)
        self.assertEqual(global_["robot_base_frame"], base_frame)

        for costmap_name, costmap in (("local", local), ("global", global_)):
            with self.subTest(costmap=costmap_name):
                scan = costmap["obstacle_layer"]["scan"]
                self.assertLessEqual(scan["min_obstacle_height"], -64.0)
                self.assertGreaterEqual(scan["max_obstacle_height"], 320.0)

        self.assertIs(type(local["width"]), int)
        self.assertIs(type(local["height"]), int)
        self.assertGreater(follow_path["min_speed_xy"], 0.0)
        self.assertGreater(follow_path["min_speed_theta"], 0.0)

    def test_navigation_bt_xml_matches_nav2_plugins_and_recovery_nodes(self) -> None:
        root = ET.parse(CONFIG / "navigate_to_pose.minecraft.xml").getroot()
        nav2 = load_yaml(CONFIG / "nav2_params.minecraft.yaml")
        recovery = root.find(".//RecoveryNode[@name='NavigateRecovery']")
        self.assertIsNotNone(recovery)
        compute = recovery.find(".//ComputePathToPose")
        follow = recovery.find(".//FollowPath")
        self.assertIsNotNone(compute)
        self.assertIsNotNone(follow)
        self.assertIn(
            compute.attrib["planner_id"],
            nav2["planner_server"]["ros__parameters"]["planner_plugins"],
        )
        self.assertIn(
            follow.attrib["controller_id"],
            nav2["controller_server"]["ros__parameters"]["controller_plugins"],
        )
        self.assertIsNotNone(recovery.find(".//Spin"))
        self.assertIsNotNone(recovery.find(".//BackUp"))

    def test_rtabmap_params_match_manifest_and_doorway_height_band(self) -> None:
        params = load_yaml(CONFIG / "rtabmap_params.minecraft.yaml")
        for key, value in params.items():
            with self.subTest(param=key):
                self.assertIsInstance(value, (bool, int, float, str))

        self.assertNotIn("Grid/Sensor", params)
        self.assertNotIn("Grid/FromDepth", params)
        self.assertIs(params["Grid/NormalsSegmentation"], False)
        self.assertLess(params["Grid/MinGroundHeight"], -1.62)
        self.assertGreater(params["Grid/MaxGroundHeight"], -1.62)
        self.assertLess(
            params["Grid/MaxGroundHeight"], params["Grid/MaxObstacleHeight"]
        )
        self.assertGreater(params["Grid/MaxObstacleHeight"], 0.18)
        self.assertLess(params["Grid/MaxObstacleHeight"], 0.38)
        self.assertEqual(params["Grid/FootprintLength"], 0.6)
        self.assertEqual(params["Grid/FootprintWidth"], 0.6)
        self.assertEqual(params["Reg/Strategy"], 0)
        mapping = load_yaml("robonix_manifest.yaml")["service"][0]["config"]
        self.assertEqual(mapping["rtabmap_params"]["Reg/Strategy"], params["Reg/Strategy"])


if __name__ == "__main__":
    unittest.main()

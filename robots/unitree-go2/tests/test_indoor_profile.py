"""No ROS, network, configuration mutation or hardware required."""

import json
import math
import os
import subprocess
import sys
import unittest
from pathlib import Path
from tempfile import TemporaryDirectory
from types import SimpleNamespace
from unittest.mock import patch

import yaml

ROOT = Path(__file__).resolve().parents[1]
HERE = ROOT / "deploy/indoor"
sys.path.insert(0, str(HERE))
import profile_go2 as indoor
from stage_sources import OVERLAYS, REPO, SOURCES, current_manifest

try:
    import numpy as np
    from mapping_scan_history import MappingScanHistory
except ImportError:
    np = None
sys.path.pop(0)


class Deployment(unittest.TestCase):
    def setUp(self):
        temp = TemporaryDirectory()
        self.addCleanup(temp.cleanup)
        self.folder = Path(temp.name)
        env = patch.dict(os.environ, {"GO2_INDOOR_HOME": temp.name}, clear=True)
        env.start()
        self.addCleanup(env.stop)

    def render(self, kind, mid="", supervised=False):
        return indoor.render(self.folder, kind, "lo", mid, supervised)

    @staticmethod
    def config(data, name):
        return next(p["config"] for p in data["primitive"] + data["service"] if p["name"] == name)

    def test_indoor_patches_apply_to_checkout(self):
        for name, target in OVERLAYS.items():
            with self.subTest(overlay=name):
                overlay = HERE / "patches" / f"{name}.patch"
                subprocess.run(
                    ["git", "apply", "--check", "--no-index", "--whitespace=error", overlay],
                    cwd=REPO / target,
                    check=True,
                )

    def test_build_and_mapping_do_not_inherit_motion(self):
        os.environ.update(
            GO2_ALLOW_MOTION="1",
            GO2_OPERATOR_PRESENT="1",
            GO2_SAFETY_ACK="stale",
            GO2_INDOOR_HOLD_ZERO="1",
            GO2_STAGED_NAV2_RUNTIME_ACK="stale",
        )
        for mode, mid in [("mapping", ""), ("continue", "a"), ("prebuild", "")]:
            data = self.render(mode, mid)
            self.assertFalse(self.config(data, "go2_chassis")["allow_motion"])
            self.assertNotIn("prepare_classic_walk", self.config(data, "go2_chassis"))
            self.assertEqual(data["env"]["GO2_ALLOW_MOTION"], "0")
            self.assertEqual(data["env"]["GO2_SAFETY_ACK"], "")
            self.assertEqual(data["env"]["GO2_INDOOR_HOLD_ZERO"], "0")
            self.assertNotIn("controllers", self.config(data, "client_gateway"))
            self.assertNotIn("GO2_FIXED_GRID_TRACKING", data["env"])
            self.assertTrue(self.config(data, "mapping")["checkpoint_auto_save"])

    def test_continue_uses_published_base(self):
        data = self.render("continue", "floor_1")
        m = self.config(data, "mapping")
        self.assertEqual(m["mapping_base_map_id"], "floor_1")
        self.assertNotIn("map_id", m)
        self.assertNotIn("nav2", [item["name"] for item in data["service"]])
        with self.assertRaises(ValueError):
            self.render("continue", "../x")
        with self.assertRaises(ValueError):
            self.render("mapping", supervised=True)
        with self.assertRaises(ValueError):
            self.render("navigation")

    def test_routes_use_live_scans_and_original_limits(self):
        data = self.render("navigation", "floor1")
        self.assertEqual(self.config(data, "mapping")["map_mode"], "localization")
        self.assertEqual(data["env"]["GO2_FIXED_GRID_TRACKING"], "amcl")
        self.assertEqual(data["env"]["GO2_GRID_SAMPLING"], "denser")
        nav = self.config(data, "nav2")
        self.assertEqual(nav["topic_remap"]["scan"], "/scanner/scan")
        self.assertEqual(nav["topic_remap"]["map"], "/robonix/map/navigation_grid")
        self.assertFalse(self.config(data, "go2_chassis")["allow_motion"])
        self.assertEqual(
            nav["velocity_output_topic"], self.config(data, "go2_chassis")["twist_in_topic"]
        )
        self.assertEqual(
            nav["dynamic_speed"], {"max_linear_speed_mps": 0.30, "default_percentage": 50}
        )
        content = (
            Path(nav["params_file"])
            .read_text()
            .replace("__ROBONIX_FOOTPRINT__", "[[1,2],[3,4],[5,6]]")
        )
        params = yaml.safe_load(content)
        self.assertIsInstance(
            params["global_costmap"]["global_costmap"]["ros__parameters"]["footprint"], str
        )
        follow = params["controller_server"]["ros__parameters"]["FollowPath"]
        self.assertEqual(follow["max_angular_accel"], 4.0)
        self.assertTrue(follow["use_collision_detection"])
        self.assertEqual(
            params["velocity_smoother"]["ros__parameters"]["max_accel"], [0.3, 0.0, 0.8]
        )
        self.assertTrue(
            Path(
                params["bt_navigator"]["ros__parameters"]["default_nav_through_poses_bt_xml"]
            ).is_file()
        )

    def test_client_is_opt_in_and_passive_until_supervised(self):
        normal = self.render("navigation", "floor1")
        self.assertNotIn("liaison", normal["system"])
        self.assertNotIn("indoor_pilot", [s["name"] for s in normal["service"]])
        folder = self.folder / "with-client"
        folder.mkdir()
        cfg = indoor.render(folder, "navigation", "lo", "floor1", client=True)
        self.assertEqual(cfg["system"]["liaison"]["listen"], "127.0.0.1:50081")
        self.assertFalse(self.config(cfg, "go2_chassis")["allow_motion"])
        self.assertNotIn("prepare_classic_walk", self.config(cfg, "go2_chassis"))
        self.assertEqual(self.config(cfg, "indoor_pilot"), dict(map_id="floor1", execute=False))
        self.assertEqual(cfg["env"]["GO2_INDOOR_LOCAL_ASR"], "1")
        self.assertEqual(self.config(cfg, "speech")["speech_backend"], "custom")
        self.assertEqual(self.config(cfg, "audio_client_bridge")["listen_host"], "127.0.0.1")
        self.assertNotIn("controllers", self.config(cfg, "client_gateway"))
        manifest = yaml.safe_load((folder / "indoor_pilot/package_manifest.yaml").read_text())
        self.assertIn("robonix/system/pilot", [c["name"] for c in manifest["capabilities"]])
        before = dict(self.config(normal, "nav2"))
        after = dict(self.config(cfg, "nav2"))
        self.assertEqual(
            Path(before.pop("params_file")).read_text(),
            Path(after.pop("params_file")).read_text(),
        )
        for config in (before, after):
            self.assertEqual(Path(config.pop("trajectory_log_dir")).name, "nav-traces")
        self.assertEqual(before, after)

    def test_client_health_is_optional_and_reports_only_deployed_contracts(self):
        old = self.folder / "previous"
        old.mkdir()
        before = indoor.render(old, "navigation", "lo", "floor1", client=True)
        self.assertNotIn("vitals", before["system"])
        binary = self.folder / "bin/robonix-vitals"
        binary.parent.mkdir()
        binary.touch(mode=0o700)
        self.assertNotIn("vitals", self.render("navigation", "floor1")["system"])
        folder = self.folder / "upgraded"
        folder.mkdir()
        cfg = indoor.render(folder, "navigation", "lo", "floor1", client=True)
        self.assertEqual(
            cfg["system"]["vitals"],
            dict(
                listen="127.0.0.1:50093",
                expected_modules=[dict(module_id="vitals", policy="required", ttl_ms=0)],
            ),
        )
        self.assertFalse(self.config(cfg, "go2_chassis")["allow_motion"])
        self.assertEqual(self.config(cfg, "indoor_pilot"), self.config(before, "indoor_pilot"))

    def test_client_supervision_uses_existing_checks(self):
        with self.assertRaises(ValueError):
            indoor.render(self.folder, "navigation", "lo", "floor1", True, True)
        with self.assertRaises(ValueError):
            indoor.render(self.folder, "mapping", "lo", client=True)

    def test_supervised_must_pass_existing_runtime_checks(self):
        with self.assertRaises(ValueError):
            self.render("navigation", "floor1", True)
        from go2_chassis.runtime_config import SAFETY_ACK, ConfigError

        # In-memory configuration validation only. No SDK, launcher or controller.
        with patch.dict(
            os.environ,
            GO2_ALLOW_MOTION="1",
            GO2_OPERATOR_PRESENT="1",
            GO2_SAFETY_ACK=SAFETY_ACK,
            GO2_STAGED_NAV2_RUNTIME_ACK=indoor.STAGED_NAV2_ACK,
            GO2_ALLOWED_MODES="0",
        ):
            with self.assertRaises(ConfigError):
                self.render("navigation", "floor1", True)
            os.environ["GO2_ALLOWED_STATE_MARKERS"] = "100,2010"
            data = self.render("navigation", "floor1", True)
            self.assertTrue(self.config(data, "go2_chassis")["allow_motion"])
            self.assertEqual(data["env"]["GO2_INDOOR_HOLD_ZERO"], "1")
            self.assertNotIn("controllers", self.config(data, "client_gateway"))
            folder = self.folder / "with-client"
            folder.mkdir()
            client = indoor.render(folder, "navigation", "lo", "floor1", True, True)
            self.assertTrue(self.config(client, "indoor_pilot")["execute"])
            self.assertEqual(self.config(client, "go2_chassis"), self.config(data, "go2_chassis"))
            self.assertTrue(self.config(data, "go2_chassis")["prepare_classic_walk"])
            os.environ["GO2_INDOOR_CLASSIC_WALK"] = "manual"
            folder = self.folder / "manual"
            folder.mkdir()
            manual = indoor.render(folder, "navigation", "lo", "floor1", True)
            self.assertNotIn("prepare_classic_walk", self.config(manual, "go2_chassis"))
            self.assertEqual(manual["env"]["GO2_INDOOR_HOLD_ZERO"], "1")
            os.environ["GO2_INDOOR_CLASSIC_WALK"] = "bad"
            with self.assertRaisesRegex(ValueError, "auto or manual"):
                self.render("navigation", "floor1", True)


    def test_commit_pins_and_private_descriptors(self):
        for key, value in SOURCES.items():
            self.assertRegex(value["commit"], r"^[a-f0-9]{40}$")
            self.assertNotIn("..", key)
        p = self.folder / "service-pcld2lscan-rbnx"
        (p / "capabilities").mkdir(parents=True)
        (p / "capabilities/scan.v1.toml").touch()
        old = json.dumps(dict(capabilities=[dict(name="a/driver"), dict(name="a/scan")]))
        (p / "package_manifest.yaml").write_text(old)
        current_manifest(p)
        self.assertEqual((p / "package_manifest.yaml").read_text(), old)
        caps = yaml.safe_load((p / "package_manifest.indoor.yaml").read_text())["capabilities"]
        self.assertEqual(caps[0], dict(name="robonix/lifecycle/driver", transport="grpc"))
        self.assertEqual(caps[1]["path"], "capabilities/scan.v1.toml")


@unittest.skipIf(np is None, "NumPy is optional for checkout-only tests")
class MappingHistory(unittest.TestCase):
    def frame(self, stamp, pose=(0, 0, 0), **ranges):
        values = [ranges.get(str(i), math.inf) for i in range(4)]
        scan = SimpleNamespace(
            ranges=values, angle_min=0.0, angle_increment=math.pi / 2, range_min=0.1, range_max=8.0
        )
        return self.history.update(stamp, pose, scan)

    def setUp(self):
        self.history = MappingScanHistory(0.5)
        self.frame(0, **{"0": 3.0, "1": 2.0})

    def test_rotation_translation_and_current_measurement_priority(self):
        self.assertEqual(self.frame(100000000, (1, 0, math.pi / 2))[3], 2.0)
        self.assertEqual(self.frame(200000000, (1, 0, math.pi / 2), **{"3": 4.0})[3], 4.0)

    def test_old_fills_never_propagate_and_time_rewind_resets(self):
        self.assertEqual(self.frame(500000000)[0], 3.0)
        self.assertTrue(np.isinf(self.frame(500000001)).all())
        self.frame(600000000, **{"0": 1.0})
        self.assertTrue(np.isinf(self.frame(100)).all())

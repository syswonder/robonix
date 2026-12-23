from __future__ import annotations
import json
import tempfile
import importlib.util
import io
import sys
import types
import unittest
from pathlib import Path
from unittest import mock


class _Primitive:
    def __init__(self, **_kwargs):
        self.declared_topics: list[tuple[tuple, dict]] = []

    @staticmethod
    def on_init(func):
        return func

    @staticmethod
    def on_shutdown(func):
        return func

    def declare_ros2_topic(self, *args, **kwargs):
        self.declared_topics.append((args, kwargs))

    @staticmethod
    def run():
        return None


def _load_driver():
    api = types.ModuleType("robonix_api")
    api.Primitive = _Primitive
    api.Ok = lambda value=None: ("ok", value)
    api.Err = lambda value=None: ("err", value)

    module_path = Path(__file__).parents[1] / "mid360_driver" / "main.py"
    spec = importlib.util.spec_from_file_location("mid360_driver_main_test", module_path)
    assert spec is not None and spec.loader is not None
    module = importlib.util.module_from_spec(spec)

    with mock.patch.dict(sys.modules, {"robonix_api": api}):
        spec.loader.exec_module(module)
    return module


class InitLifecycleTests(unittest.TestCase):
    def test_default_transfer_format_is_ros2_pointcloud2(self):
        driver = _load_driver()
        proc = mock.Mock(pid=1234, stdout=io.BytesIO(b""))

        with (
            mock.patch.object(driver, "_resolve_livox_config", return_value="/tmp/mid360.json"),
            mock.patch.object(driver.subprocess, "Popen", return_value=proc) as popen,
        ):
            driver._spawn_livox({})

        self.assertEqual(popen.call_args.kwargs["env"]["LIVOX_XFER_FORMAT"], "0")

    def test_init_starts_one_static_transform_publisher(self):
        driver = _load_driver()

        with (
            mock.patch.object(driver, "_spawn_livox"),
            mock.patch.object(driver, "_wait_for_pointcloud", return_value=True),
            mock.patch.object(driver, "_spawn_stp") as spawn_stp,
        ):
            result = driver.init({"extrinsics": {"x": 0.1}})

        self.assertEqual(result[0], "ok")
        spawn_stp.assert_called_once_with({"extrinsics": {"x": 0.1}})
        self.assertEqual(len(driver.cap.declared_topics), 1)

    def test_manifest_uses_implicit_shared_lifecycle_driver(self):
        manifest = (Path(__file__).parents[1] / "package_manifest.yaml").read_text()
        self.assertNotIn("- name: robonix/primitive/lidar/driver", manifest)
        self.assertNotIn("- name: robonix/lifecycle/driver", manifest)



    def test_resolve_livox_config_from_build_workspace(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            template = {
                "MID360": {
                    "host_net_info": {
                        "cmd_data_ip": "192.168.1.50",
                        "push_msg_ip": "192.168.1.50",
                        "point_data_ip": "192.168.1.50",
                        "imu_data_ip": "192.168.1.50",
                    }
                },
                "lidar_configs": [{"ip": "192.168.1.161"}],
            }
            (cfg_dir / "MID360_config.json").write_text(json.dumps(template))
            driver = _load_driver()
            with mock.patch.object(driver, "_pkg_root", pkg_root):
                out_path = Path(
                    driver._resolve_livox_config(
                        {"lidar_ip": "192.168.1.133", "host_ip": "192.168.1.10"}
                    )
                )
            self.assertTrue(out_path.is_file())
            generated = json.loads(out_path.read_text())
            self.assertEqual(generated["lidar_configs"][0]["ip"], "192.168.1.133")
            for k in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip"):
                self.assertEqual(generated["MID360"]["host_net_info"][k], "192.168.1.10")

    def test_patched_launch_uses_generated_json_and_custom_frame_id(self) -> None:
        patch_text = (Path(__file__).resolve().parents[1] / "src" / "livox_ros_driver2.patch").read_text()
        added_lines = [
            line[1:]
            for line in patch_text.splitlines()
            if line.startswith("+") and not line.startswith("+++") and "os.environ.get(" in line
        ]
        self.assertEqual(len(added_lines), 4, f"expected 4 env override lines in patch, got {added_lines}")

        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            template = {
                "MID360": {
                    "host_net_info": {
                        "cmd_data_ip": "192.168.1.50",
                        "push_msg_ip": "192.168.1.50",
                        "point_data_ip": "192.168.1.50",
                        "imu_data_ip": "192.168.1.50",
                    }
                },
                "lidar_configs": [{"ip": "192.168.1.161"}],
            }
            (cfg_dir / "MID360_config.json").write_text(json.dumps(template))
            driver = _load_driver()
            with mock.patch.object(driver, "_pkg_root", pkg_root):
                generated_cfg = driver._resolve_livox_config(
                    {"lidar_ip": "192.168.1.133", "host_ip": "192.168.1.10"}
                )

            ns: dict = {"os": __import__("os"), "cur_config_path": str(cfg_dir)}
            env = {
                "LIVOX_MID360_CONFIG": generated_cfg,
                "LIVOX_FRAME_ID": "benben_lidar",
                "LIVOX_XFER_FORMAT": "0",
                "LIVOX_PUBLISH_FREQ": "20.0",
            }
            with mock.patch.dict(ns["os"].environ, env, clear=False):
                exec("\n".join(added_lines), ns)

            self.assertEqual(ns["user_config_path"], generated_cfg)
            self.assertEqual(ns["frame_id"], "benben_lidar")
            self.assertEqual(ns["xfer_format"], 0)
            self.assertEqual(ns["publish_freq"], 20.0)

if __name__ == "__main__":
    unittest.main()

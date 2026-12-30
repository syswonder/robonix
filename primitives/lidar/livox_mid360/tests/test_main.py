from __future__ import annotations
import json
import tempfile
import importlib.util
import io
import os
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


def _template():
    return {
        "lidar_summary_info": {"lidar_type": 8},
        "MID360": {
            "lidar_net_info": {
                "cmd_data_port": 56100,
                "push_msg_port": 56200,
                "point_data_port": 56300,
                "imu_data_port": 56400,
                "log_data_port": 56500,
            },
            "host_net_info": {
                "cmd_data_ip": "192.168.1.50",
                "cmd_data_port": 56101,
                "push_msg_ip": "192.168.1.50",
                "push_msg_port": 56201,
                "point_data_ip": "192.168.1.50",
                "point_data_port": 56301,
                "imu_data_ip": "192.168.1.50",
                "imu_data_port": 56401,
                "log_data_ip": "",
                "log_data_port": 56501,
            },
        },
        "lidar_configs": [{"ip": "192.168.1.161"}],
    }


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
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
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
            self.assertNotIn("Mid360s", generated)
            host_net = generated["MID360"]["host_net_info"]
            self.assertIsInstance(host_net, dict)
            for key in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip"):
                self.assertEqual(host_net[key], "192.168.1.10")
            self.assertEqual(host_net["log_data_ip"], "")
            self.assertEqual(host_net["cmd_data_port"], 56101)
            self.assertEqual(
                generated["MID360"]["lidar_net_info"]["point_data_port"], 56300
            )

    def test_resolve_livox_config_keeps_legacy_object_layout_for_mid360(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
            driver = _load_driver()
            with mock.patch.object(driver, "_pkg_root", pkg_root):
                out_path = Path(
                    driver._resolve_livox_config(
                        {
                            "lidar_model": "mid360",
                            "lidar_ip": "192.168.1.133",
                            "host_ip": "192.168.1.10",
                        }
                    )
                )
            generated = json.loads(out_path.read_text())
            expected = _template()
            for key in ("cmd_data_ip", "push_msg_ip", "point_data_ip", "imu_data_ip"):
                expected["MID360"]["host_net_info"][key] = "192.168.1.10"
            expected["lidar_configs"][0]["ip"] = "192.168.1.133"
            self.assertEqual(generated, expected)

    def test_resolve_livox_config_selects_mid360s_section(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
            driver = _load_driver()
            with mock.patch.object(driver, "_pkg_root", pkg_root):
                out_path = Path(
                    driver._resolve_livox_config(
                        {
                            "lidar_ip": "192.168.1.170",
                            "host_ip": "192.168.1.5",
                            "lidar_model": "mid360s",
                        }
                    )
                )
            generated = json.loads(out_path.read_text())
            self.assertIn("Mid360s", generated)
            self.assertNotIn("MID360", generated)
            host_net = generated["Mid360s"]["host_net_info"][0]
            self.assertEqual(host_net["lidar_ip"], ["192.168.1.170"])
            self.assertEqual(host_net["host_ip"], "192.168.1.5")
            self.assertEqual(host_net["point_data_port"], 56301)
            self.assertEqual(generated["lidar_configs"][0]["ip"], "192.168.1.170")

    def test_resolve_livox_config_rejects_unknown_model(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
            driver = _load_driver()
            with mock.patch.object(driver, "_pkg_root", pkg_root):
                with self.assertRaisesRegex(ValueError, "unknown lidar_model"):
                    driver._resolve_livox_config(
                        {
                            "lidar_ip": "192.168.1.170",
                            "host_ip": "192.168.1.5",
                            "lidar_model": "mid270",
                        }
                    )

    def test_resolve_livox_config_uses_model_and_ip_env_fallbacks(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
            driver = _load_driver()
            env = {
                "LIVOX_LIDAR_MODEL": "mid360s",
                "LIVOX_LIDAR_IP": "192.168.1.170",
                "LIVOX_HOST_IP": "192.168.1.5",
            }
            with (
                mock.patch.object(driver, "_pkg_root", pkg_root),
                mock.patch.dict(os.environ, env, clear=False),
            ):
                out_path = Path(driver._resolve_livox_config({}))
            generated = json.loads(out_path.read_text())
            host_net = generated["Mid360s"]["host_net_info"][0]
            self.assertEqual(host_net["lidar_ip"], ["192.168.1.170"])
            self.assertEqual(host_net["host_ip"], "192.168.1.5")
            self.assertEqual(generated["lidar_configs"][0]["ip"], "192.168.1.170")

    def test_resolve_livox_config_selects_mid360l_section(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
            driver = _load_driver()
            with mock.patch.object(driver, "_pkg_root", pkg_root):
                out_path = Path(
                    driver._resolve_livox_config(
                        {
                            "lidar_ip": "192.168.1.170",
                            "host_ip": "192.168.1.5",
                            "lidar_model": " Mid360L ",
                        }
                    )
                )
            generated = json.loads(out_path.read_text())
            self.assertIn("Mid360l", generated)
            self.assertNotIn("MID360", generated)
            self.assertNotIn("Mid360s", generated)

    def test_resolve_livox_config_uses_matching_section_from_multi_section_template(self) -> None:
        template = _template()
        template["Mid360s"] = {
            "lidar_net_info": dict(template["MID360"]["lidar_net_info"]),
            "host_net_info": {
                **template["MID360"]["host_net_info"],
                "point_data_port": 57301,
            },
        }
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(template))
            driver = _load_driver()
            with mock.patch.object(driver, "_pkg_root", pkg_root):
                out_path = Path(
                    driver._resolve_livox_config(
                        {
                            "lidar_ip": "192.168.1.170",
                            "host_ip": "192.168.1.5",
                            "lidar_model": "mid360s",
                        }
                    )
                )
            generated = json.loads(out_path.read_text())
            self.assertIn("Mid360s", generated)
            self.assertNotIn("MID360", generated)
            host_net = generated["Mid360s"]["host_net_info"][0]
            self.assertEqual(host_net["point_data_port"], 57301)

    def test_resolve_livox_config_accepts_host_net_info_array_template(self) -> None:
        template = _template()
        template["MID360"]["host_net_info"] = [template["MID360"]["host_net_info"]]
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(template))
            driver = _load_driver()
            with mock.patch.object(driver, "_pkg_root", pkg_root):
                out_path = Path(
                    driver._resolve_livox_config(
                        {"lidar_ip": "192.168.1.133", "host_ip": "192.168.1.10"}
                    )
                )
            generated = json.loads(out_path.read_text())
            host_net = generated["MID360"]["host_net_info"][0]
            self.assertEqual(host_net["point_data_port"], 56301)
            self.assertEqual(host_net["host_ip"], "192.168.1.10")

    def test_resolve_livox_config_host_ip_auto_detection_failure_raises(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
            driver = _load_driver()
            no_src = mock.Mock(stdout="RTNETLINK answers: Network is unreachable\n")
            with (
                mock.patch.object(driver, "_pkg_root", pkg_root),
                mock.patch.dict(os.environ, {"LIVOX_HOST_IP": ""}, clear=False),
                mock.patch.object(driver.subprocess, "run", return_value=no_src),
            ):
                with self.assertRaisesRegex(RuntimeError, "cannot resolve host IP"):
                    driver._resolve_livox_config({"lidar_ip": "192.168.1.133"})

    def test_resolve_livox_config_host_ip_auto_and_whitespace(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
            driver = _load_driver()
            route = mock.Mock(
                stdout="192.168.1.133 dev eth0 src 192.168.55.5 uid 0\n"
            )
            with (
                mock.patch.object(driver, "_pkg_root", pkg_root),
                mock.patch.object(driver.subprocess, "run", return_value=route) as run,
            ):
                out_path = Path(
                    driver._resolve_livox_config(
                        {"host_ip": " AUTO ", "lidar_ip": " 192.168.1.133\n"}
                    )
                )
            generated = json.loads(out_path.read_text())
            host_net = generated["MID360"]["host_net_info"]
            self.assertEqual(host_net["cmd_data_ip"], "192.168.55.5")
            self.assertEqual(host_net["point_data_ip"], "192.168.55.5")
            self.assertEqual(generated["lidar_configs"][0]["ip"], "192.168.1.133")
            self.assertEqual(
                run.call_args.args[0], ["ip", "-4", "route", "get", "192.168.1.133"]
            )

    def test_resolve_livox_config_strips_env_whitespace(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            pkg_root = Path(tmp)
            cfg_dir = pkg_root / "rbnx-build" / "ws" / "src" / "livox_ros_driver2" / "config"
            cfg_dir.mkdir(parents=True)
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
            driver = _load_driver()
            env = {
                "LIVOX_LIDAR_MODEL": " mid360s ",
                "LIVOX_LIDAR_IP": " 192.168.1.170 ",
                "LIVOX_HOST_IP": " 192.168.1.5\n",
            }
            with (
                mock.patch.object(driver, "_pkg_root", pkg_root),
                mock.patch.dict(os.environ, env, clear=False),
            ):
                out_path = Path(driver._resolve_livox_config({}))
            generated = json.loads(out_path.read_text())
            host_net = generated["Mid360s"]["host_net_info"][0]
            self.assertEqual(host_net["host_ip"], "192.168.1.5")
            self.assertEqual(host_net["lidar_ip"], ["192.168.1.170"])
            self.assertEqual(generated["lidar_configs"][0]["ip"], "192.168.1.170")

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
            (cfg_dir / "MID360_config.json").write_text(json.dumps(_template()))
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

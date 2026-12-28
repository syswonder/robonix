import ast
import json
import math
import os
import queue
import subprocess
import sys
import tempfile
import unittest
from pathlib import Path
from unittest.mock import Mock, patch

from nav2_wrapper.configuration import resolve_velocity_output_topic
from nav2_wrapper.speed_control import speed_settings


ROOT = Path(__file__).resolve().parent


class NavigationMcpEnvelopeTest(unittest.IsolatedAsyncioTestCase):
    @classmethod
    def setUpClass(cls):
        try:
            from fastmcp import Client
            from nav2_wrapper import atlas_bridge
        except ModuleNotFoundError as error:
            raise unittest.SkipTest(
                f"navigation MCP runtime dependencies/codegen unavailable: {error}"
            ) from error
        cls.Client = Client
        cls.bridge = atlas_bridge

    def setUp(self):
        state = patch.multiple(
            self.bridge,
            _ros_node=None,
            _goal_states={},
            _goal_handles={},
            _last_run_id="",
            _nav_queue=queue.Queue(),
        )
        state.start()
        self.addCleanup(state.stop)

    async def asyncSetUp(self):
        self.client = self.Client(self.bridge.nav._mcp_app)
        await self.client.__aenter__()
        self.addAsyncCleanup(self.client.__aexit__, None, None, None)

    async def _call_tool(self, name, arguments):
        result = await self.client.call_tool_mcp(name, arguments)
        self.assertFalse(result.isError, result.content)
        return json.loads(result.content[0].text)

    async def _assert_reply(self, name, arguments, expected, grpc_response):
        self.assertEqual(
            {
                field.name: getattr(grpc_response, field.name)
                for field in grpc_response.DESCRIPTOR.fields
            },
            expected,
        )
        handler = getattr(self.bridge, name)
        reply = handler(handler._robonix_input_cls.from_dict(arguments))
        self.assertIsInstance(reply, handler._robonix_output_cls)
        self.assertEqual(reply.to_dict(), expected)
        self.assertEqual(await self._call_tool(name, arguments), expected)

    async def test_uninitialized_navigate_returns_typed_rejection(self):
        expected = {
            "accepted": False, "run_id": "", "detail": "ROS2 not initialized",
        }
        await self._assert_reply(
            "navigate", {"goal": {}}, expected,
            self.bridge._NavigateServicer().Navigate(
                self.bridge.navigation_pb2.Navigate_Request(), None,
            ),
        )
        self.assertTrue(self.bridge._nav_queue.empty())
        self.assertEqual(self.bridge._goal_states, {})

    async def test_missing_runs_return_typed_status_and_cancel_replies(self):
        for run_id in ("missing-run", ""):
            with self.subTest(run_id=run_id):
                await self._assert_reply(
                    "status", {"run_id": run_id},
                    {"known": False, "state": "FAILED", "detail": "unknown run_id"},
                    self.bridge._StatusServicer().GetNavigationStatus(
                        self.bridge.navigation_pb2.GetNavigationStatus_Request(
                            run_id=run_id,
                        ), None,
                    ),
                )
                await self._assert_reply(
                    "cancel", {"run_id": run_id},
                    {"accepted": False, "detail": "unknown run_id"},
                    self.bridge._CancelServicer().CancelNavigation(
                        self.bridge.navigation_pb2.CancelNavigation_Request(
                            run_id=run_id,
                        ), None,
                    ),
                )

    async def test_terminal_runs_remain_known_and_reject_cancel(self):
        self.bridge._last_run_id = "terminal-run"
        for state in ("SUCCEEDED", "FAILED", "CANCELED"):
            self.bridge._goal_states["terminal-run"] = {
                "state": state, "detail": "terminal detail",
            }
            for run_id in ("terminal-run", ""):
                with self.subTest(state=state, run_id=run_id):
                    await self._assert_reply(
                        "status", {"run_id": run_id},
                        {"known": True, "state": state, "detail": "terminal detail"},
                        self.bridge._StatusServicer().GetNavigationStatus(
                            self.bridge.navigation_pb2.GetNavigationStatus_Request(
                                run_id=run_id,
                            ), None,
                        ),
                    )
                    await self._assert_reply(
                        "cancel", {"run_id": run_id},
                        {"accepted": False, "detail": f"run is already {state.lower()}"},
                        self.bridge._CancelServicer().CancelNavigation(
                            self.bridge.navigation_pb2.CancelNavigation_Request(
                                run_id=run_id,
                            ), None,
                        ),
                    )

    async def test_accepted_navigation_status_and_queued_cancel(self):
        self.bridge._ros_node = object()
        reply = await self._call_tool("navigate", {"goal": {
            "header": {"frame_id": "map"},
            "pose": {
                "position": {"x": 1.5, "y": -2.0},
                "orientation": {"w": 1.0},
            },
        }})
        run_id = reply["run_id"]
        self.assertTrue(run_id)
        self.assertEqual(reply, {
            "accepted": True, "run_id": run_id, "detail": "queued",
        })
        self.assertEqual(self.bridge._last_run_id, run_id)
        self.assertEqual(self.bridge._nav_queue.get_nowait(), (run_id, {
            "frame_id": "map", "x": 1.5, "y": -2.0, "yaw": 0.0,
        }))
        self.assertEqual(await self._call_tool("status", {"run_id": ""}), {
            "known": True, "state": "PENDING", "detail": "queued",
        })
        self.assertEqual(await self._call_tool("cancel", {"run_id": ""}), {
            "accepted": True, "detail": "canceled before dispatch",
        })
        self.assertTrue(self.bridge._goal_states[run_id]["cancel_requested"])
        self.assertEqual(await self._call_tool("status", {"run_id": run_id}), {
            "known": True, "state": "CANCELED", "detail": "canceled before dispatch",
        })

    async def test_running_cancel_still_reaches_the_action_handle(self):
        goal_handle = Mock()
        self.bridge._last_run_id = "active-run"
        self.bridge._goal_states["active-run"] = {
            "state": "RUNNING", "detail": "navigating",
        }
        self.bridge._goal_handles["active-run"] = goal_handle
        self.assertEqual(await self._call_tool("cancel", {"run_id": ""}), {
            "accepted": True, "detail": "cancel requested",
        })
        goal_handle.cancel_goal_async.assert_called_once_with()
        goal_handle.cancel_goal_async.return_value.add_done_callback.assert_called_once()
        self.assertTrue(self.bridge._goal_states["active-run"]["cancel_requested"])

    async def test_unexpected_and_transport_exceptions_remain_mcp_errors(self):
        for name, implementation, arguments in (
            ("navigate", "_navigate_impl", {"goal": {}}),
            ("status", "_status_impl", {"run_id": "run"}),
            ("cancel", "_cancel_impl", {"run_id": "run"}),
        ):
            for error in (
                RuntimeError("unexpected failure"),
                self.bridge.grpc.RpcError("transport unavailable"),
            ):
                with self.subTest(tool=name, error=type(error).__name__):
                    with patch.object(self.bridge, implementation, side_effect=error):
                        handler = getattr(self.bridge, name)
                        with self.assertRaises(type(error)) as raised:
                            handler(handler._robonix_input_cls.from_dict(arguments))
                        self.assertIs(raised.exception, error)
                        result = await self.client.call_tool_mcp(name, arguments)
                    self.assertTrue(result.isError)
                    self.assertIn(str(error), result.content[0].text)


class RuntimeIntegrationTest(unittest.TestCase):
    def test_guard_depth_freshness_is_enabled_only_for_a_started_adapter(self):
        source = ast.parse((ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text())
        function = next(
            node for node in source.body
            if isinstance(node, ast.FunctionDef) and node.name == "_spawn_velocity_guard"
        )
        namespace = {
            "os": os, "sys": sys, "math": math,
            "subprocess": Mock(), "threading": Mock(),
            "resolve_velocity_output_topic": resolve_velocity_output_topic,
            "_speed_settings": speed_settings({"dynamic_speed": {
                "max_linear_speed_mps": 0.3, "default_percentage": 100,
            }}),
            "_GUARD_SPEED_LIMIT_TOPIC": "/test/speed_limit",
            "_DEPTH_CLOUD_TOPIC": "/test/depth_points",
            "_pkg_root": ROOT, "_pump_output": Mock(),
            "log": Mock(),
            "terminal_window_for_guard": lambda override, _params: (
                float(override) if override is not None else 0.2,
                "config" if override is not None else "fallback",
            ),
        }
        exec(compile(ast.Module(body=[function], type_ignores=[]), "<guard-spawn>", "exec"), namespace)
        for enabled, timeout in ((False, None), (True, None), (True, 2.5)):
            with self.subTest(enabled=enabled, timeout=timeout):
                namespace["_depth_cloud_proc"] = Mock() if enabled else None
                namespace["subprocess"].Popen.reset_mock()
                config = {} if timeout is None else {"depth_obstacles": {"source_timeout_s": timeout}}
                with patch.dict(os.environ, {"ROBONIX_GUARD_DEPTH_TOPIC": "/inherited/depth"}):
                    namespace["_spawn_velocity_guard"](config, "/tmp/test-nav2-params.yaml")
                environment = namespace["subprocess"].Popen.call_args.kwargs["env"]
                self.assertEqual(
                    environment["ROBONIX_GUARD_DEPTH_TOPIC"],
                    "/test/depth_points" if enabled else "",
                )
                if enabled:
                    self.assertEqual(float(environment["ROBONIX_GUARD_DEPTH_TIMEOUT_S"]), timeout or 1.0)
        for timeout in (0, -1, math.nan, math.inf, -math.inf, "bad"):
            with self.subTest(timeout=timeout):
                namespace["_depth_cloud_proc"] = Mock()
                namespace["subprocess"].Popen.reset_mock()
                with self.assertRaises(ValueError):
                    namespace["_spawn_velocity_guard"](
                        {"depth_obstacles": {"source_timeout_s": timeout}},
                        "/tmp/test-nav2-params.yaml",
                    )
                namespace["subprocess"].Popen.assert_not_called()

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
            runtime_proto = root / "runtime-proto"
            package.mkdir()
            deploy.mkdir()
            fake_bin.mkdir()
            runtime_proto.mkdir()
            (runtime_proto / "atlas.proto").write_text(
                'syntax = "proto3";\n', encoding="utf-8"
            )
            proto_staging = package / "rbnx-build" / "proto-staging"
            proto_staging.mkdir(parents=True)
            (proto_staging / "navigation.proto").write_text(
                'syntax = "proto3";\n', encoding="utf-8"
            )
            docker_args = root / "docker.args"
            docker = fake_bin / "docker"
            docker.write_text(
                '#!/usr/bin/env bash\n'
                'if [[ "${1:-}" == run ]]; then\n'
                '  if [[ " $* " == *" --network none "* ]]; then\n'
                '    for arg in "$@"; do\n'
                '      if [[ "$arg" == *:/proto-gen ]]; then\n'
                '        output="${arg%:/proto-gen}"\n'
                '        touch "$output/atlas_pb2.py"\n'
                '        touch "$output/navigation_pb2.py"\n'
                '        touch "$output/robonix_contracts_pb2_grpc.py"\n'
                '      fi\n'
                '    done\n'
                '    exit 0\n'
                '  fi\n'
                '  printf "%s\\n" "$@" > "$DOCKER_ARGS_FILE"\n'
                "fi\n",
                encoding="utf-8",
            )
            docker.chmod(0o755)
            rbnx = fake_bin / "rbnx"
            rbnx.write_text(
                '#!/usr/bin/env bash\n'
                'if [[ "${1:-}" == path && "${2:-}" == runtime-proto ]]; then\n'
                '  echo "$RUNTIME_PROTO_DIR"\n'
                'else\n'
                '  echo /tmp/robonix-api\n'
                'fi\n',
                encoding="utf-8",
            )
            rbnx.chmod(0o755)
            env = os.environ.copy()
            env.update(
                {
                    "PATH": f"{fake_bin}:/usr/bin:/bin",
                    "DOCKER_ARGS_FILE": str(docker_args),
                    "RUNTIME_PROTO_DIR": str(runtime_proto),
                    "RBNX_PACKAGE_ROOT": str(package),
                    "RBNX_INVOCATION_CWD": str(deploy),
                    "ROBONIX_SOURCE_PATH": str(root / "source"),
                    "ROBONIX_NAV2_FORCE": "docker",
                }
            )
            Path(env["ROBONIX_SOURCE_PATH"]).mkdir()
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
            self.assertIn(
                f"{env['ROBONIX_SOURCE_PATH']}:{env['ROBONIX_SOURCE_PATH']}:ro",
                args,
            )
            self.assertIn(
                f"{package}/rbnx-build/codegen/nav2_proto_gen:"
                "/nav2/rbnx-build/codegen/proto_gen:ro",
                args,
            )

    def test_nav_consumes_provider_pinned_canonical_odom(self):
        source = (ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text()
        self.assertIn('"odom",  "robonix/primitive/chassis/odom"', source)
        self.assertIn('providers = dict(cfg.get("provider_ids", {}) or {})', source)
        self.assertIn("provider_id=provider_id", source)
        self.assertNotIn('("odom",  "robonix/service/map/odom"', source)

    def test_pointcloud_projection_is_explicit(self):
        source = (ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text()
        self.assertIn("scan_projection_config(cfg)", source)
        self.assertIn('"rtabmap_util", "lidar_deskewing"', source)
        self.assertIn('"scan:=/scanner/scan_raw"', source)
        self.assertIn('"-m", "nav2_wrapper.scan_filter"', source)

    def test_final_velocity_guard_owns_cmd_vel(self):
        source = (ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text()
        guard = (ROOT / "nav2_wrapper" / "velocity_guard.py").read_text()
        self.assertIn("('cmd_vel', 'cmd_vel_guard_input')", source)
        # The smoother feeds the guard, through the Collision Monitor when
        # the deployment configures one.
        self.assertIn("('cmd_vel_smoothed', '{smoothed}')", source)
        self.assertIn('smoothed = _COLLISION_MONITOR_INPUT if collision_monitor else "cmd_vel_guard_input"', source)
        self.assertIn('ros["cmd_vel_out_topic"] = "cmd_vel_guard_input"', source)
        self.assertIn('"-m", "nav2_wrapper.velocity_guard"', source)
        self.assertIn('output_topic = resolve_velocity_output_topic(cfg)', source)
        self.assertIn('"ROBONIX_VELOCITY_OUTPUT_TOPIC": output_topic', source)
        self.assertIn('output_topic = resolve_velocity_output_topic({})', guard)
        self.assertIn('create_publisher(Twist, output_topic, 10)', guard)
        self.assertNotIn('create_publisher(Twist, "/cmd_vel"', guard)
        start = (ROOT / "scripts" / "start.sh").read_text()
        self.assertIn('"${ROBONIX_VELOCITY_OUTPUT_TOPIC+x}" == "x"', start)
        self.assertIn('"${VELOCITY_OUTPUT_ARGS[@]}"', start)

    def test_dynamic_speed_uses_nav2_live_speed_limit_without_replacing_goal(self):
        source = (ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text()
        guard = (ROOT / "nav2_wrapper" / "velocity_guard.py").read_text()
        manifests = [
            (ROOT / name).read_text()
            for name in (
                "package_manifest.yaml",
                "package_manifest.jetson-docker.yaml",
                "package_manifest.jetson-native.yaml",
            )
        ]

        self.assertIn("from nav2_msgs.msg import SpeedLimit", source)
        self.assertIn(
            "node.create_publisher(\n            _SpeedLimit, settings.topic, 10",
            source,
        )
        self.assertIn(
            "_GUARD_SPEED_LIMIT_TOPIC = "
            '"/robonix/navigation/speed_limit_guard"',
            source,
        )
        self.assertIn("guard_publisher.publish(message)", source)
        self.assertIn("ROBONIX_NAV_GUARD_SPEED_LIMIT_TOPIC", guard)
        self.assertIn("def _speed_channels_available()", source)
        self.assertIn("node.create_timer(1.0, _refresh_speed_subscriber)", source)
        self.assertNotIn("node.create_timer(1.0, _republish_speed_limit)", source)
        self.assertIn("def _adjust_speed_impl(", source)
        self.assertIn("def _set_speed_limit_impl(", source)
        self.assertIn("def _get_speed_limit_impl()", source)
        self.assertIn("_publish_speed_limit(decision.percentage)", source)
        speed_source = source[source.index("def _adjust_speed_impl"):]
        self.assertNotIn("_nav_queue.put", speed_source)
        self.assertIn("ROBONIX_NAV_MAX_LINEAR_SPEED_MPS", source)
        self.assertIn("bounded_linear_velocity(", guard)
        for manifest in manifests:
            self.assertIn("robonix/service/navigation/adjust_speed", manifest)
            self.assertIn(
                "robonix/service/navigation/set_speed_limit",
                manifest,
            )
            self.assertIn(
                "robonix/service/navigation/get_speed_limit",
                manifest,
            )

    def test_controller_output_mux_route_is_opt_in_and_fully_forwarded(self):
        source = (ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text()
        config = (ROOT / "nav2_wrapper" / "configuration.py").read_text()
        spec = (ROOT / "config.spec").read_text()
        self.assertIn(
            "resolve_controller_velocity_output_topic(cfg)", source
        )
        self.assertIn(
            "controller_velocity_output_topic="
            "controller_velocity_output_topic",
            source,
        )
        self.assertIn(
            'cfg["controller_velocity_output_topic"]', config
        )
        self.assertIn("controller_velocity_output_topic:", spec)
        self.assertIn("old_controller", source)
        self.assertIn("('cmd_vel', 'cmd_vel_nav')", source)

    def test_invalid_velocity_topic_is_rejected_before_dependency_discovery(self):
        source = (ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text()
        validation = source.index("resolve_velocity_output_topic(cfg)", source.index("def init"))
        discovery = source.index("_build_remap_args(cfg)", source.index("def init"))
        self.assertLess(validation, discovery)
        self.assertIn('return Err(f"invalid velocity_output_topic: {error}")', source)

    def test_failed_init_cleans_up_nav_children(self):
        source = (ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text()
        self.assertIn(
            'except Exception as e:  # noqa: BLE001\n        _kill_nav2()\n'
            '        return Err(f"spawn nav2 failed: {e}")',
            source,
        )

    def test_cancel_is_latched_before_action_handle_exists(self):
        source = (ROOT / "nav2_wrapper" / "atlas_bridge.py").read_text()
        self.assertIn('state["cancel_requested"] = True', source)
        self.assertIn('state["state"] = "CANCELED"', source)
        self.assertIn("cancel queued until goal acceptance", source)
        self.assertIn("if cancel_requested:\n        _issue_cancel(gh, gid)", source)
        self.assertIn("def _cancel_response_cb", source)

    def test_docker_runtime_supports_interface_bound_cyclonedds(self):
        dockerfile = (ROOT / "docker" / "Dockerfile").read_text(encoding="utf-8")
        start = (ROOT / "scripts" / "start.sh").read_text(encoding="utf-8")
        self.assertIn("ros-humble-rmw-cyclonedds-cpp", dockerfile)
        self.assertIn('-e CYCLONEDDS_URI="${CYCLONEDDS_URI:-}"', start)
        self.assertIn(
            '-e ROBONIX_PROVIDER_BIND_HOST="${ROBONIX_PROVIDER_BIND_HOST:-0.0.0.0}"',
            start,
        )
        self.assertIn(
            '-e ROBONIX_ADVERTISE_HOST="${ROBONIX_ADVERTISE_HOST:-}"', start
        )

    def test_docker_codegen_matches_and_validates_runtime_protobuf(self):
        dockerfile = (ROOT / "docker" / "Dockerfile").read_text(encoding="utf-8")
        start = (ROOT / "scripts" / "start.sh").read_text(encoding="utf-8")
        entrypoint = (ROOT / "docker" / "entrypoint.sh").read_text(
            encoding="utf-8"
        )

        self.assertIn("'setuptools>=77,<80'", dockerfile)
        self.assertIn("grpcio-tools>=1.60.0", dockerfile)
        self.assertIn('runtime_proto="$(rbnx path runtime-proto)"', start)
        self.assertIn("--network none", start)
        self.assertIn("python3 -m grpc_tools.protoc", start)
        self.assertIn("[importlib.import_module(name) for name in modules]", start)
        self.assertIn("codegen/nav2_proto_gen", start)
        self.assertIn(
            "/nav2/rbnx-build/codegen/proto_gen:ro",
            start,
        )
        self.assertIn("missing runtime-compatible protobuf stubs", entrypoint)

    def test_docker_runtime_stays_on_mcp_v1(self):
        """Keep robonix-api's mcp.server.fastmcp import available."""
        dockerfile = (ROOT / "docker" / "Dockerfile").read_text(encoding="utf-8")
        self.assertIn("'mcp>=1.28.1,<2'", dockerfile)
        self.assertIn("'fastmcp>=3,<4'", dockerfile)

    def test_codegen_is_mcp_only_for_every_deployment_target(self):
        build = (ROOT / "scripts" / "build.sh").read_text(encoding="utf-8")
        native_start = (ROOT / "scripts" / "start_native.sh").read_text(
            encoding="utf-8"
        )
        docker_entrypoint = (ROOT / "docker" / "entrypoint.sh").read_text(
            encoding="utf-8"
        )

        self.assertIn("FLAGS=(--mcp)", build)
        self.assertNotIn("--ros2", build)
        self.assertNotIn("ROS2_IDL", build)
        for runtime_script in (native_start, docker_entrypoint):
            self.assertNotIn("codegen/ros2_idl", runtime_script)

    def test_config_directory_contains_only_the_neutral_template(self):
        names = sorted(path.name for path in (ROOT / "config").glob("*"))
        self.assertEqual(names, ["nav2_params.example.yml"])

    def test_frozen_legacy_assets_are_internal_compatibility_data(self):
        names = sorted(
            path.name for path in (ROOT / "nav2_wrapper" / "legacy_config").glob("*")
        )
        self.assertEqual(
            names,
            [
                "nav2_params.yml",
                "nav2_params_ranger_mini_v3.yml",
                "nav2_params_sim.yml",
                "nav2_params_slam.yml",
                "ranger_mini_v3_navigate.xml",
            ],
        )
        spec = (ROOT / "config.spec").read_text()
        self.assertIn("\nspecVersion: 1\n", spec)
        self.assertIn("\n  params_file:\n", spec)
        readme = (ROOT / "README.md").read_text()
        self.assertNotIn("params_profile:", readme)


if __name__ == "__main__":
    unittest.main()

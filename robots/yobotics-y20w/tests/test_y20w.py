"""Hardware-free checks for Y20W command routing and LCM frames."""

from contextlib import nullcontext
from importlib.util import module_from_spec, spec_from_file_location
import json
from pathlib import Path
import sys
import socketserver
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, call, patch


ROOT = Path(__file__).resolve().parents[1]


def load(package, modules):
    folder = ROOT / package
    target = folder / folder.name / "main.py"
    spec = spec_from_file_location(folder.name + ".main", target)
    module = module_from_spec(spec)
    with patch.dict(sys.modules, modules), patch.object(sys, "path", [str(folder), *sys.path]):
        spec.loader.exec_module(module)
    return module


class Provider:
    def __init__(self, **kwargs):
        pass

    def on_init(self, fn):
        return fn

    on_activate = on_deactivate = on_shutdown = on_init

    def grpc(self, *args, **kwargs):
        return lambda fn: fn

    mcp = grpc

    def connect_capability(self, *args):
        return nullcontext(NS(endpoint="test"))


def command(linear_x=0, linear_y=0, angular_z=0, duration_sec=0):
    return NS(linear_x=linear_x, linear_y=linear_y, angular_z=angular_z,
              duration_sec=duration_sec, forward_m=0, rotate_deg=0, linear_z=0,
              angular_x=0, angular_y=0)


def request(state=0, **args):
    return NS(state=state, **vars(command(**args)))


class ChassisTests(unittest.TestCase):
    def setUp(self):
        api = NS(Primitive=Provider, Skill=Provider, Ok=lambda: True, Err=lambda reason: False,
                 ATLAS=Mock(), Transport=NS(GRPC="grpc"))
        self.api = api
        modules = {
            "robonix_api": api,
            "chassis_pb2": NS(MoveCommand=command, ExecuteMoveCommand_Request=NS,
                               ExecuteMoveCommand_Response=NS),
            "std_msgs_pb2": NS(String=NS),
            "quadruped_pb2": NS(SetPosture_Request=NS, SetPosture_Response=NS),
        }
        chassis = self.chassis = load("primitives/chassis_lcm", modules)
        self.assertTrue(chassis.init({}))
        self.assertTrue(chassis.activate())
        self.addCleanup(chassis.shutdown)
        modules.update(
            grpc=NS(insecure_channel=lambda *a, **k: nullcontext(None)),
            chassis_control_mcp=NS(Move_Request=NS, Move_Response=NS),
            robonix_contracts_pb2_grpc=NS(
                RobonixPrimitiveChassisMoveStub=lambda _: NS(
                    ExecuteMoveCommand=lambda req, timeout: chassis.move(req, None)),
                RobonixPrimitiveQuadrupedPostureStub=lambda _: NS(
                    SetPosture=lambda req, timeout: chassis.posture(req, None)),
            ),
        )
        self.skill = load("skills/chassis_control", modules)
        self.skill.activate()

    def test_default_dry_run_and_bounded_velocity(self):
        response = self.skill.move(request(linear_x=9, angular_z=-4))
        self.assertTrue(response.accepted)
        data = json.loads(response.message)
        self.assertTrue(data["dry_run"])
        self.assertEqual((data["linear_x"], data["angular_z"], data["duration_sec"]),
                         (0.9, -0.05, 0.5))
        self.assertTrue(self.skill.move(request()).accepted)
        self.assertFalse(self.chassis._busy())

    def test_postures_use_separate_contract(self):
        driver = self.chassis._driver
        with patch.object(driver, "send_velocity") as send:
            for state in (1, 2, 3):
                self.assertTrue(self.skill.move(request(state)).accepted)
                send.assert_called_with(0.0, 0.0, 0.0, state=state)
            self.assertFalse(self.skill.move(request(1, linear_x=0.1)).accepted)
            self.assertFalse(self.skill.move(request(4)).accepted)
            self.assertEqual(send.call_count, 3)

    def test_rejected_moves_are_not_reported_as_success(self):
        for duration in (-1, 3, float("inf")):
            self.assertFalse(self.skill.move(request(linear_x=0.1, duration_sec=duration)).accepted)
        self.assertFalse(self.skill.move(request(linear_y=float("nan"))).accepted)
        self.chassis.shutdown()
        self.assertFalse(self.skill.move(request(linear_x=0.1)).accepted)
        self.assertFalse(self.chassis.init({"dry_run": "false"}))

    def test_distance_is_not_silently_treated_as_stop(self):
        cmd = command()
        cmd.forward_m = 1
        response = self.chassis.move(NS(command=cmd), None)
        self.assertEqual(json.loads(response.status.data)["status"], "rejected")

    def test_lcm_wire_mapping_without_network(self):
        bus = Mock()
        with patch.dict(sys.modules, {"lcm": NS(LCM=lambda url: bus)}):
            driver = self.chassis.LcmChassisDriver("test", "NAV_CONTROL", 0, 0, False)
        driver.send_velocity(0.1, -0.2, 0.03)
        channel, raw = bus.publish.call_args.args
        self.assertEqual(channel, "NAV_CONTROL")
        with patch.object(sys, "path", [str(ROOT / "primitives/chassis_lcm"), *sys.path]):
            from chassis_lcm.lcm_types.navigationtmp import navigationtmp
        frame = navigationtmp.decode(raw)
        self.assertEqual(tuple(frame.velocity), (0.1, -0.2, 0.03))
        self.assertEqual((frame.yaw_velocity, frame.state), (0, 0))

    def test_disabled_ros_components_require_no_workspace(self):
        stack = load("primitives/ros2_robot_stack", {"robonix_api": self.api})
        self.assertTrue(stack.init({"start_livox": False, "start_lio": False}))
        self.assertFalse(stack.init({"start_livox": True, "start_lio": False}))

class NavigationTests(unittest.TestCase):
    def setUp(self):
        api = NS(Service=Provider, Ok=lambda: True, Err=lambda reason: False)
        with patch.object(socketserver, "ThreadingUnixStreamServer", object, create=True):
            self.route = load("services/route_navigation", {"robonix_api": api})
        self.assertTrue(self.route.init({
            "enabled": True,
            "nav_setup": str(ROOT / "scripts/start_package.sh"),
            "goals_path": str(ROOT / "config/navigation/goals.yaml"),
            "config_path": str(ROOT / "config/navigation/config.yaml"),
        }))
        self.route._set_navigation_enabled = Mock(return_value=(True, "ok"))

    def test_probe_uses_navigation_topics(self):
        self.route._ros_check = Mock(return_value=(True, "data: true"))
        self.assertTrue(self.route._navigation_ready()[0])
        self.assertIn("/lio/robo/odom", self.route._ros_check.call_args_list[0].args[0])

    def test_cancellation_during_readiness_never_enables_output(self):
        def ready():
            self.route._cancel()
            return True, "ok"

        self.route._navigation_ready = ready
        self.assertFalse(self.route._start_route()["accepted"])
        self.route._set_navigation_enabled.assert_called_once_with(False)

    def test_enable_timeout_blocks_restart_until_disable_confirmed(self):
        self.route._navigation_ready = Mock(return_value=(True, "ok"))
        output = self.route._set_navigation_enabled
        output.side_effect = [(False, "timeout"), (False, "timeout"), (True, "disabled")]
        self.assertFalse(self.route._start_route()["accepted"])
        self.assertFalse(self.route._start_route()["accepted"])
        self.assertEqual(output.call_args_list, [call(True), call(False)])
        self.assertTrue(self.route._cancel()["accepted"])

    def test_cancel_retains_unfinished_process(self):
        proc = Mock()
        self.route._state["process"] = proc
        self.route._stop_group = Mock(side_effect=[False, True])
        self.assertFalse(self.route._cancel()["accepted"])
        self.assertIs(self.route._state["process"], proc)
        self.assertFalse(self.route._start_route()["accepted"])
        self.assertTrue(self.route._cancel()["accepted"])
        self.assertIsNone(self.route._state["process"])

    def test_disabled_service_performs_no_ros_calls(self):
        self.assertTrue(self.route.init({}))
        self.assertTrue(self.route.activate())
        self.assertTrue(self.route.shutdown())
        self.route._set_navigation_enabled.assert_not_called()

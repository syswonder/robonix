import tempfile
import unittest
from pathlib import Path

from nav2_wrapper.terminal_window import (
    FALLBACK_TERMINAL_XY_M,
    resolve_terminal_window,
    resolve_terminal_window_file,
    terminal_window_for_guard,
)


def controller_params(plugin_block, plugin_type="dwb_core::DWBLocalPlanner", checker_xy=0.25):
    return {
        "controller_server": {
            "ros__parameters": {
                "controller_plugins": ["FollowPath"],
                "goal_checker_plugins": ["general_goal_checker"],
                "FollowPath": {"plugin": plugin_type, **plugin_block},
                "general_goal_checker.xy_goal_tolerance": checker_xy,
                "general_goal_checker.yaw_goal_tolerance": 0.30,
            }
        }
    }


class TerminalWindowTest(unittest.TestCase):
    def test_dwb_nested_parent_parameter_yields_window(self):
        # Nav2's RotateToGoalCritic reads the plugin-level parameter
        # (rotate_to_goal.cpp: searchAndGetParam, declared default 0.25) and
        # latches its rotating phase inside that radius.
        self.assertEqual(
            resolve_terminal_window(controller_params({"xy_goal_tolerance": 0.30})),
            0.30,
        )

    def test_dwb_flat_dotted_parent_parameter_yields_window(self):
        params = controller_params({})
        params["controller_server"]["ros__parameters"][
            "FollowPath.xy_goal_tolerance"
        ] = 0.30
        self.assertEqual(resolve_terminal_window(params), 0.30)

    def test_dwb_without_parent_parameter_uses_upstream_default(self):
        # The critic's own declared default, regardless of the goal checker's
        # tolerance: DWB rotates inside 0.25 m even with a tighter checker.
        self.assertEqual(
            resolve_terminal_window(controller_params({}, checker_xy=0.15)),
            FALLBACK_TERMINAL_XY_M,
        )

    def test_critic_specific_tolerance_key_is_inert_and_ignored(self):
        # <plugin>.RotateToGoal.xy_goal_tolerance does not exist in any nav2
        # branch (galactic, humble and main all read the parent parameter).
        # A stale YAML key must not widen the window past DWB's latch radius:
        # the reviewer replayed the original incident with this key at 0.50.
        params = controller_params({"RotateToGoal.xy_goal_tolerance": 0.50})
        self.assertEqual(resolve_terminal_window(params), FALLBACK_TERMINAL_XY_M)

    def test_controller_without_dwb_plugin_uses_goal_checker(self):
        self.assertEqual(
            resolve_terminal_window(
                controller_params(
                    {},
                    plugin_type="nav2_regulated_pure_pursuit_controller::RegulatedPurePursuitController",
                )
            ),
            0.25,
        )

    def test_plugin_block_without_plugin_type_falls_to_goal_checker(self):
        params = controller_params({})
        del params["controller_server"]["ros__parameters"]["FollowPath"]["plugin"]
        self.assertEqual(resolve_terminal_window(params), 0.25)

    def test_missing_controller_server_yields_none(self):
        self.assertIsNone(resolve_terminal_window({}))
        self.assertIsNone(resolve_terminal_window({"controller_server": {}}))
        self.assertIsNone(resolve_terminal_window(None))
        self.assertIsNone(resolve_terminal_window("not-a-mapping"))

    def test_explicit_config_overrides_derivation(self):
        window, source = terminal_window_for_guard(0.5, "irrelevant")
        self.assertEqual((window, source), (0.5, "config"))

    def test_absent_config_derives_from_params(self):
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav2_params.yml"
            path.write_text(
                "controller_server:\n"
                "  ros__parameters:\n"
                "    controller_plugins: ['FollowPath']\n"
                "    FollowPath:\n"
                "      plugin: 'dwb_core::DWBLocalPlanner'\n"
                "      xy_goal_tolerance: 0.30\n",
                encoding="utf-8",
            )
            window, source = terminal_window_for_guard(None, str(path))
        self.assertEqual((window, source), (0.30, "nav2"))

    def test_unreadable_params_fall_back_to_nav2_upstream_default(self):
        window, source = terminal_window_for_guard(None, "/nonexistent/nav2_params.yml")
        self.assertEqual((window, source), (FALLBACK_TERMINAL_XY_M, "fallback"))
        self.assertEqual(FALLBACK_TERMINAL_XY_M, 0.25)

    def test_malformed_params_yaml_falls_back_instead_of_raising(self):
        # yaml.YAMLError is not a ValueError; without catching it a tab or an
        # unclosed bracket in the deployment's own params file would crash
        # the spawn instead of degrading to the fallback window.
        with tempfile.TemporaryDirectory() as tmp:
            path = Path(tmp) / "nav2_params.yml"
            path.write_text(
                "controller_server:\n\tros__parameters: {x: [1,\n",
                encoding="utf-8",
            )
            window, source = terminal_window_for_guard(None, str(path))
        self.assertEqual((window, source), (FALLBACK_TERMINAL_XY_M, "fallback"))

    def test_invalid_explicit_config_fails_closed(self):
        with self.assertRaises(ValueError):
            terminal_window_for_guard(0, "irrelevant")
        with self.assertRaises(ValueError):
            terminal_window_for_guard("wide", "irrelevant")


if __name__ == "__main__":
    unittest.main()

"""Deployment defaults and published MCP schemas; no hardware or service calls."""

import asyncio
from copy import deepcopy
import json
from pathlib import Path
import tempfile
from types import SimpleNamespace
import unittest
from unittest.mock import AsyncMock, Mock, patch
from uuid import UUID

import yaml

from rbnx_pick.scene import Profiles
from rbnx_pick.tasks import PickTasks


class ProfileDefaultsTest(unittest.TestCase):
    def setUp(self):
        self.temp = tempfile.TemporaryDirectory()
        self.addCleanup(self.temp.cleanup)
        self.profile = {
            "observation_pose": "",
            "approach_height_m": 0.2,
            "speed_scale": 0.15,
            "vertical_speed_scale": 0.1,
            "vertical_tolerance_deg": 2.0,
            "maximum_calibration_error_m": 0.02,
            "observation_validity_s": 120,
            "gripper_timeout_s": 7,
            "jaw_axis_offset_deg": 135.0,
            "jaw_alignment_confirmed": True,
        }
        workcell = SimpleNamespace(
            max_speed=0.2, depth_calibrated=False, maximum_error=0.001, grasp_z=0.1
        )
        workcell.config = {"destination_aliases": {"box": "bin"}}
        workcell.destinations = {"bin": {}}
        workcell.require_name = Mock()
        workcell.calibrated = lambda profile: workcell
        self.workcell = workcell

    def profiles(self, names=("tabletop",), default="tabletop"):
        target = Path(self.temp.name) / "profiles.yaml"
        target.write_text(yaml.safe_dump({
            "profiles": {name: deepcopy(self.profile) for name in names}
        }))
        return Profiles({"profiles_path": str(target), "default_profile_id": default}, self.workcell)

    def test_blank_alias_and_explicit_id_select_concrete_deployment_default(self):
        profiles = self.profiles(default="tabletop")
        for value in ("", "default", "tabletop", "  ", " tabletop "):
            with self.subTest(value=value):
                self.assertEqual(profiles.get(value)[0], "tabletop")

    def test_alias_uses_configured_default_instead_of_hardcoded_tabletop(self):
        profiles = self.profiles(("sideways", "tabletop"), default="sideways")
        self.assertEqual(profiles.get("default")[0], "sideways")
        self.assertEqual(profiles.get("tabletop")[0], "tabletop")

    def test_invalid_policy_rejected_before_any_action(self):
        for value in ({"auto_place": "true"}, {"auto_place": True}, {"auto_home": True},
                      {"auto_enable_arm": 1}, {"arm_enable_timeout_s": 0},
                      {"auto_place": True, "default_place_destination": "typo"}):
            with self.subTest(value=value), self.assertRaises(ValueError):
                self.profile["execution"] = value
                self.profiles()

    def test_per_profile_actions_are_isolated(self):
        self.profile["execution"] = dict(auto_enable_arm=True, auto_place=True, default_place_destination="box")
        profiles = self.profiles(("tabletop", "hold"))
        target = Path(self.temp.name) / "profiles.yaml"
        del profiles.profiles["hold"]["execution"]
        target.write_text(yaml.safe_dump(dict(profiles=profiles.profiles)))
        cfg = dict(profiles_path=str(target), default_profile_id="tabletop")
        profiles = Profiles(cfg, self.workcell)
        self.assertEqual(profiles.get("")[1]["execution"]["default_place_destination"], "bin")
        self.assertFalse(profiles.get("hold")[1]["execution"]["auto_place"])
        self.assertFalse(profiles.get("hold")[1]["execution"]["auto_enable_arm"])
        with self.assertRaisesRegex(ValueError, "profiles"):
            Profiles(dict(cfg, auto_place=True), self.workcell)

    def test_real_profile_named_default_takes_precedence(self):
        profiles = self.profiles(("default", "tabletop"))
        self.assertEqual(profiles.get("")[0], "tabletop")
        self.assertEqual(profiles.get("default")[0], "default")

    def test_unknown_name_lists_available_ids_without_fallback(self):
        profiles = self.profiles(("tabletop", "sideways"))
        with self.assertRaisesRegex(ValueError, "Unknown grasp profile") as caught:
            profiles.get("typo")
        message = str(caught.exception)
        self.assertIn("sideways, tabletop", message)
        self.assertIn("Deployment default: 'tabletop'", message)

    def test_missing_configured_default_still_rejected_at_initialization(self):
        with self.assertRaisesRegex(ValueError, "Unknown grasp profile"):
            self.profiles(default="missing")

    def test_alias_does_not_bypass_profile_validation(self):
        profiles = self.profiles()
        profiles.profiles["tabletop"]["jaw_alignment_confirmed"] = False
        with self.assertRaisesRegex(ValueError, "verified tool closing axis"):
            profiles.get("default")

    def test_discovery_exposes_profile_ids_without_motion(self):
        tasks = object.__new__(PickTasks)
        tasks.profiles = self.profiles(("tabletop", "sideways"))
        tasks.base_workcell = SimpleNamespace(frame="base", destinations={"bin": {}})
        tasks.destination_aliases = {"box": "bin"}
        tasks.profiles.execution["tabletop"].update(auto_place=True, default_place_destination="bin")
        tasks.client = Mock()
        result = tasks.destinations()
        self.assertEqual(result["default_profile_id"], "tabletop")
        self.assertEqual(result["available_profile_ids"], ["sideways", "tabletop"])
        self.assertTrue(result["automatic_actions"]["auto_place"])
        self.assertEqual(result["destinations"][0]["aliases"], ["box"])
        self.assertEqual(set(result["request_ids"]), {"pick", "place", "home"})
        ids = [*result["request_ids"].values(), *tasks.destinations()["request_ids"].values()]
        self.assertEqual(len(set(ids)), 6)
        self.assertTrue(all(UUID(value).version == 4 for value in ids))
        self.assertEqual(tasks.client.mock_calls, [])

    def test_discovery_and_execution_agree_on_pick_sequence(self):
        for enabled in (False, True):
            with self.subTest(auto_place=enabled):
                tasks = object.__new__(PickTasks)
                tasks.profiles = self.profiles()
                tasks.base_workcell = SimpleNamespace(frame="base", destinations={"bin": {}})
                tasks.destination_aliases = {}
                tasks.profiles.execution["tabletop"].update(auto_place=enabled, default_place_destination="bin")
                tasks._stage = tasks._update = tasks._completed_step = Mock()
                tasks._pick_only = Mock(return_value={"holding": "CONFIRMED"})
                tasks._place = Mock(return_value=dict(destination="bin", evidence={}))
                tasks._home = Mock(return_value={"final_pose": {}})
                policy = tasks.destinations()["invocation_policy"]
                self.assertEqual(policy["configured_pick_steps"], ["pick", "place", "home"] if enabled else ["pick"])
                self.assertEqual(policy["configured_place_steps"], ["place"])
                result = tasks._pick({}, "block", "")
                self.assertEqual(result["holding"], "RELEASED" if enabled else "CONFIRMED")
                self.assertEqual(tasks._place.called, enabled)
                self.assertEqual(tasks._home.called, enabled)

    def test_failed_placement_does_not_start_home(self):
        tasks = object.__new__(PickTasks)
        tasks.profiles = self.profiles()
        tasks.profiles.execution["tabletop"].update(auto_place=True, default_place_destination="bin")
        tasks._stage = tasks._update = tasks._completed_step = Mock()
        tasks._pick_only = Mock(return_value={"holding": "CONFIRMED"})
        tasks._place = Mock(side_effect=ValueError("RELEASE_NOT_CONFIRMED"))
        tasks._home = Mock()
        with self.assertRaisesRegex(ValueError, "RELEASE_NOT_CONFIRMED"):
            tasks._pick({}, "block", "")
        tasks._home.assert_not_called()

    def test_place_forwards_resolved_id_and_preserves_carried_profile(self):
        for supplied, expected in (("default", "tabletop"), ("", "sideways")):
            with self.subTest(supplied=supplied):
                tasks = object.__new__(PickTasks)
                tasks.profiles = self.profiles(("tabletop", "sideways"))
                tasks.carrying = {"profile_id": "sideways"}
                tasks._check_cancel = Mock()
                tasks._update = Mock()
                tasks._completed_step = Mock()
                tasks._place_only = Mock(return_value={"holding": "RELEASED"})
                tasks._place({"kind": "place"}, "bin", supplied, "")
                self.assertEqual(tasks._place_only.call_args.args[2], expected)


class McpProfileDefaultsTest(unittest.TestCase):
    @classmethod
    def setUpClass(cls):
        from rbnx_pick import provider
        cls.module = provider

    def test_mcp_and_atlas_schemas_agree_that_profile_is_optional(self):
        module = self.module
        tools = {tool.name: tool for tool in asyncio.run(module.app.list_tools())}
        with patch.object(module.provider, "declare_mcp") as declare:
            module.declare_async_contracts()
        schemas = {
            call.args[0].rsplit("/", 1)[-1]: json.loads(call.kwargs["input_schema_json"])
            for call in declare.call_args_list[:2]
        }
        for action in ("pick", "place"):
            for schema in (tools[action].inputSchema, schemas[action]):
                with self.subTest(action=action, schema=schema):
                    self.assertNotIn("profile_id", schema["required"])
                    self.assertNotIn("completion_mode", schema["properties"])
                    self.assertIn("request_id", schema["required"])
                    self.assertEqual(schema["properties"]["profile_id"]["default"], "")

    def test_reject_removed_call_overrides_before_dispatch(self):
        module = self.module
        with patch.object(module, "execute_action", new_callable=AsyncMock) as execute:
            for name, params in (("pick", {"object_description": "block"}),
                                 ("place", {"destination": "bin", "pose_json": ""})):
                with self.subTest(name=name), self.assertRaisesRegex(TypeError, "completion_mode"):
                    asyncio.run(module.app.call_tool(
                        name, dict(params, request_id="stale", completion_mode="manual")
                    ))
            execute.assert_not_called()

    def test_omitted_profile_reaches_generated_request_as_empty_string(self):
        module = self.module
        response = SimpleNamespace(to_dict=lambda: {"state": "PENDING"})
        with patch.object(module, "execute_action", new_callable=AsyncMock, return_value=response) as execute:
            asyncio.run(module.app.call_tool("pick", dict(object_description="potato", request_id="pick-1")))
            self.assertEqual(execute.call_args.args[1].profile_id, "")
            asyncio.run(module.app.call_tool("place", dict(destination="bin", request_id="place-1", pose_json="")))
            self.assertEqual(execute.call_args.args[1].profile_id, "")

if __name__ == "__main__":
    unittest.main()

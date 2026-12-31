# SPDX-License-Identifier: MulanPSL-2.0
from contextlib import closing, ExitStack
import copy
from io import BytesIO
import json
from pathlib import Path
import tempfile
import threading
from types import SimpleNamespace
import unittest
from urllib.error import HTTPError, URLError
from unittest.mock import Mock, patch

import numpy as np

from handeye import workflow, geometry, grasp
from pick_return import run
from pick_return import model_api, runtime, session
from pick_return.model_api import decide as request_decision


class ActionTest(unittest.TestCase):
    def setUp(self):
        self.stack = ExitStack()
        self.addCleanup(self.stack.close)
        self.root = Path(self.stack.enter_context(tempfile.TemporaryDirectory()))
        self.settings = self.root / "settings.json"
        workflow.save_json(self.settings, {
            "operation_dir": str(self.root),
            "calibration_config": "config.json", "artifacts_dir": "outputs",
            "object_height_mm": 50, "object_description": "black box",
            "allowed_xy_mm": [[220, 630], [-90, 0]],
            "home_flange_mm_deg": [500, -30, 424, 180, 0, 0]})
        workflow.save_json(self.root / "config.json", {})
        self.config = {"_plane": {"normal": [0, 0, 1], "offset_mm": 0},
                       "robot": {}, "motion": {"enabled": True, "speed_mm_s": 50,
                                 "workspace_min_mm": [220, -90, -90],
                                 "workspace_max_mm": [630, 0, 620]},
                       "tcp": {"measured_and_verified": True, "flange_to_tcp_mm_deg": [0, 0, 174, 0, 0, 0]}}
        self.pose = [500, -30, 250, 180, 0, 0]
        self.hardware_session = "hardware-session-1"
        for name, value in (("arm", self.hardware_session), ("gripper", "pgi-session")):
            device = self.stack.enter_context(closing(session.Guard(self.root, name)))
            device.publish_session(value, "config")
        self.hand = {"initialization_raw": 1, "grip_status_raw": 1,
                     "position_raw": 1000, "io_mode_raw": 0,
                     "configuration": {"force_setpoint_percent": 20,
                                       "speed_setpoint_percent": 1, "target_position_raw": 1000}}
        self.moves = []
        self.hand_commands = []
        self.cancel = threading.Event()
        self.fail_visual = None
        self.hardware = type("FakeHardware", (), {})()
        self.hardware.session_id = self.hardware_session
        self.hardware.gripper_session = "pgi-session"
        self.hardware.settings = json.loads(self.settings.read_text())
        self.hardware.before_command = lambda: None
        self.hardware.prepare_hand = Mock()
        self.hardware.check_view = lambda: None
        self.hardware.pgi = run.PGISettings()
        self.hardware._pgi_reading = lambda: SimpleNamespace(
            fault="", hand=SimpleNamespace(**self.hand, **self.hand["configuration"]))
        self.hardware.hand_status = lambda: run.HardwareClient.hand_status(self.hardware)
        patches = [
            patch.dict("os.environ", {"VLM_BASE_URL": "https://model.invalid/v1", "VLM_API_KEY": "dummy"}),
            patch.object(run, "intersect_pixel_plane", side_effect=self.point),
            patch.object(runtime, "move", side_effect=self.move),
            patch.object(runtime, "observe", side_effect=self.observe),
            patch.object(runtime, "hand_move", side_effect=self.hand_move),
            patch.object(runtime, "stopped", side_effect=self.stopped),
            patch.object(runtime, "current_arm", side_effect=lambda client, cancel: self.stopped(client)),
            patch.object(model_api, "decide", side_effect=self.decide),
            patch("builtins.print"),
        ]
        for item in patches:
            self.stack.enter_context(item)

    @staticmethod
    def point(pixel, *_):
        return [525 + (pixel[0] - 10) * 5, -55 + (pixel[1] - 10) * 2.5, 50]

    def move(self, client, config, plane, purpose, start, target, cancel, heights):
        tcp = workflow.tcp_transform(config)
        grasp.require_stage(config, plane, purpose,
                            geometry.target_flange(geometry.pose_to_transform(start), tcp),
                            geometry.target_flange(geometry.pose_to_transform(target), tcp), heights=heights)
        self.moves.append(purpose)
        self.pose = list(target)
        return self.pose.copy()

    def hand_move(self, client, target, cancel, *, releasing):
        self.hand_commands.append(target)
        self.hand["position_raw"] = 479 if target == 0 else 1000
        self.hand["grip_status_raw"] = 2 if target == 0 else 1
        self.hand["configuration"]["target_position_raw"] = target
        return copy.deepcopy(self.hand)

    def observe(self, client, output, tcp, image_size, cancel):
        output.write_bytes(output.name.encode())
        return output, self.pose.copy(), {"status": {"enabled": True, "mode": 5}, "capture_stability": {}}

    def stopped(self, client):
        flange = geometry.target_flange(geometry.pose_to_transform(self.pose), workflow.tcp_transform(self.config))
        return {"state": {"enabled": True, "mode": 5},
                "flange_pose_mm_deg": geometry.transform_to_pose(flange)}

    def decide(self, images, schema, prompt, output):
        return {"decision": "abort" if output.stem == self.fail_visual else "proceed",
                "reason": "test observation", "top_corners_px": [[10, 10], [20, 10], [20, 30], [10, 30]]}

    def action(self, action):
        self.hardware.calibration = (self.config,
            {"K": np.eye(3), "dist": [], "image_size": [1280, 720]},
            {"T_flange_camera": np.eye(4)}, ("config", json.dumps(self.config)))
        with session.action_state(self.settings, action, run=action) as (state, _, _):
            run.Cycle(self.settings, self.cancel, self.hardware, action).execute(action, state)
        session.finish(session.state_path(self.settings), self.root, action, action,
                       state["task_id"], canceled=False)
        return session.read(session.state_path(self.settings))

    def test_slow_close_leaves_lift_to_contact_and_rearms_the_next_view(self):
        self.hardware.check_view = lambda: run.HardwareClient.check_view(self.hardware)

        def slow_close(*args, **kwargs):
            self.hardware.view_deadline = 0
            return self.hand_move(*args, **kwargs)

        with patch.object(runtime, "hand_move", side_effect=slow_close):
            self.action("pick")
        self.assertEqual(self.moves[-1], "Lift object")
        self.assertTrue(np.isfinite(self.hardware.view_deadline))

    def test_pick_reuses_the_gripper_reading_from_final_stop(self):
        status = Mock(wraps=self.hardware.hand_status)

        def decide(images, schema, prompt, output):
            if output.stem == "lift-check":
                self.hardware.hand_status = status
            return self.decide(images, schema, prompt, output)

        def stopped(client):
            return {**self.stopped(client), "hand": client.hand_status()}

        with patch.object(model_api, "decide", side_effect=decide), patch.object(runtime, "stopped", stopped):
            self.assertEqual(self.action("pick")["phase"], "HOLDING")
        status.assert_called_once_with()

    def test_visual_lift_cannot_override_invalid_pgi_feedback(self):
        def decide(images, schema, prompt, output):
            if output.stem == "lift-check":
                self.hand["grip_status_raw"] = 3
            return self.decide(images, schema, prompt, output)

        with patch.object(model_api, "decide", side_effect=decide):
            with self.assertRaisesRegex(RuntimeError, "PGI feedback"):
                self.action("pick")
        self.assertEqual(session.read(session.state_path(self.settings))["phase"], "FAILED")
        self.assertEqual(self.moves[-1], "Lift object")
        self.assertEqual(self.hand_commands, [0])

    def test_pick_rejects_empty_jaws_after_visual_success(self):
        def decide(images, schema, prompt, output):
            if output.stem == "lift-check":
                self.hand.update(grip_status_raw=1, position_raw=self.hand["configuration"]["target_position_raw"])
            return self.decide(images, schema, prompt, output)

        with patch.object(model_api, "decide", side_effect=decide):
            with self.assertRaisesRegex(RuntimeError, "Box contact was lost"):
                self.action("pick")
        self.assertEqual(session.read(session.state_path(self.settings))["phase"], "FAILED")
        self.assertEqual(self.hand_commands, [0])

    def test_place_requires_contact_even_at_the_recorded_position(self):
        def close_at_target(*args, **kwargs):
            self.hand_move(*args, **kwargs)
            self.hand["position_raw"] = self.hand["configuration"]["target_position_raw"]
            return copy.deepcopy(self.hand)

        with patch.object(runtime, "hand_move", side_effect=close_at_target):
            self.action("pick")
        self.hand["grip_status_raw"] = 1
        self.moves.clear()
        with self.assertRaisesRegex(RuntimeError, "Gripper state changed"):
            self.action("place")
        self.assertEqual(self.moves, [])
        self.assertEqual(self.hand_commands, [0])

    def test_arm_restart_during_lift_decision_blocks_success(self):
        def decide(images, schema, prompt, output):
            if output.stem == "lift-check":
                self.hardware.session_id = "restarted"
            return self.decide(images, schema, prompt, output)

        with patch.object(model_api, "decide", side_effect=decide):
            with self.assertRaisesRegex(RuntimeError, "session changed"):
                self.action("pick")
        self.assertEqual(session.read(session.state_path(self.settings))["phase"], "FAILED")
        self.assertEqual(self.hand_commands, [0])

    def test_completion_records_measured_pose_after_placement_verification(self):
        self.action("pick")

        def drift(*args):
            self.pose[0] += 2
            return self.decide(*args)

        with patch.object(model_api, "decide", side_effect=drift):
            self.action("place")
        state = session.read(session.state_path(self.settings))
        self.assertEqual(state["phase"], "PLACED")
        self.assertAlmostEqual(state["pose"][0], self.pose[0])
        self.assertNotIn("Return home", self.moves)

    def test_disabled_arm_at_home_completion_keeps_owner(self):
        self.action("pick")
        self.action("place")

        def disable(client):
            sample = self.stopped(client)
            if self.moves[-1] == "Return home":
                sample["state"].update(enabled=False, mode=4)
            return sample

        with patch.object(runtime, "stopped", side_effect=disable):
            with self.assertRaisesRegex(RuntimeError, "enabled"):
                self.action("home")
        self.assertTrue((self.root / "owner").is_file())

    def test_three_calls_have_distinct_physical_outcomes(self):
        picked = self.action("pick")
        self.assertEqual(picked["phase"], "HOLDING")
        self.assertEqual(self.hand_commands, [0])
        self.assertEqual(self.moves[-1], "Lift object")
        self.assertNotIn("Place object", self.moves)
        self.assertNotIn("Return home", self.moves)
        self.assertAlmostEqual(self.pose[2], 65)
        self.assertTrue(Path(picked["initial_image"]).is_file())

        self.moves.clear()
        placed = self.action("place")
        self.assertEqual(placed["phase"], "PLACED")
        self.assertEqual(self.hand_commands, [0, 1000])
        self.assertEqual(self.moves, ["Place object", "Postplace retreat", "Grasp clearance retreat"])
        np.testing.assert_allclose(self.pose[:2], picked["xy"])
        self.assertAlmostEqual(self.pose[2], 202)

        self.moves.clear()
        self.pose[2] -= 0.001  # The arm can settle just below the requested height.
        with patch.dict("os.environ", {}, clear=True):
            finished = self.action("home")
        self.assertEqual(finished["phase"], "EMPTY")
        self.assertEqual(self.moves[-1], "Return home")
        np.testing.assert_allclose(self.pose[:3], [500, -30, 250])
        self.assertEqual(self.hand_commands, [0, 1000])
        session.require("pick", finished)
        self.hardware.prepare_hand.assert_called_once_with(self.cancel)

    def test_failed_preparation_prevents_pick(self):
        self.hardware.prepare_hand.side_effect = RuntimeError("PGI preparation failed")
        with self.assertRaisesRegex(RuntimeError, "PGI preparation failed"):
            self.action("pick")
        self.assertEqual(self.moves, [])
        self.assertEqual(self.hand_commands, [])
        runtime.observe.assert_not_called()

    def use_board(self):
        self.hardware.settings["allowed_xy_mm"] = "board"
        self.config["board"] = dict(inner_corners=[9, 6], square_size_mm=25,
                                    print_size_verified=True, top_left_black=True)
        self.config["_plane"]["T_base_board"] = geometry.pose_to_transform(
            [450, -92.5, 0, 0, 0, 0]).tolist()

    def test_base_rectangle_ignores_the_calibration_board_position(self):
        self.use_board()
        self.config["_plane"]["T_base_board"][0][3] = 1000
        self.hardware.settings["allowed_xy_mm"] = [[500, 600], [-75, 0]]
        for action, phase in (("pick", "HOLDING"), ("place", "PLACED"), ("home", "EMPTY")):
            self.assertEqual(self.action(action)["phase"], phase)

    def test_second_view_outside_base_rectangle_prevents_descent(self):
        self.hardware.settings["allowed_xy_mm"] = [[500, 552], [-75, 0]]

        def shifted_view(images, schema, prompt, output):
            decision = self.decide(images, schema, prompt, output)
            if output.stem == "aligned-target":
                decision["top_corners_px"] = [[x + 1, y] for x, y in decision["top_corners_px"]]
            return decision

        with patch.object(model_api, "decide", side_effect=shifted_view):
            with self.assertRaisesRegex(ValueError, "outside configured work area"):
                self.action("pick")
        self.assertNotIn("Pregrasp descent", self.moves)
        self.assertNotIn(0, self.hand_commands)

    def test_board_and_distinct_tool_bounds_allow_the_cycle(self):
        self.use_board()
        self.config["motion"].update(workspace_min_mm=[220, -90, 180],
                                     tcp_workspace_min_mm=[400, -80, 25],
                                     tcp_workspace_max_mm=[590, -5, 270])
        for action, phase in (("pick", "HOLDING"), ("place", "PLACED"), ("home", "EMPTY")):
            self.assertEqual(self.action(action)["phase"], phase)

    def test_edge_straddling_box_rejected_before_hover(self):
        self.use_board()
        self.config["_plane"]["T_base_board"][0][3] = 560
        with self.assertRaisesRegex(ValueError, "outside configured work area"):
            self.action("pick")
        self.assertEqual(self.moves, [])

    def test_return_alignment_would_cross_flange_limit(self):
        self.use_board()
        self.hardware.settings["home_flange_mm_deg"] = [500, -30, 424, 180, 30, 0]
        with self.assertRaisesRegex(ValueError, "flange X"):
            self.action("pick")
        self.assertNotIn("Pregrasp descent", self.moves)
        self.assertEqual(self.hand_commands, [])

    def test_setup_uses_the_measured_tcp_and_retains_workspace_checks(self):
        self.config["tcp"]["flange_to_tcp_mm_deg"][2] = 183
        tcp, home, _, _ = run.check_setup(self.config, self.hardware.settings, "pick")
        self.assertEqual(tcp[2, 3], 183)
        self.assertAlmostEqual(home[2], 241)
        self.config["tcp"]["measured_and_verified"] = False
        with self.assertRaisesRegex(ValueError, "measured TCP"):
            self.action("pick")
        self.assertEqual(self.moves, [])
        self.assertEqual(self.hand_commands, [])

    def test_home_needs_no_grasp_or_vision_settings(self):
        self.hardware.settings.pop("object_height_mm")
        self.hardware.settings.pop("allowed_xy_mm")
        self.config["motion"]["max_snapshot_age_s"] = 0
        _, home, area, _ = run.check_setup(self.config, self.hardware.settings, "home")
        self.assertIsNone(area)
        self.assertAlmostEqual(home[2], 250)
        self.action("home")

    def test_place_checks_the_recorded_pose_with_driver_tolerances(self):
        original = self.action("pick")
        self.pose = original["pose"].copy()
        self.pose[5] += 1.01
        with self.assertRaisesRegex(RuntimeError, "expected pose"):
            self.action("place")
        self.pose[5] -= .51
        self.action("place")

    def test_cycle_accepts_the_installed_normal_joint_limit(self):
        self.config["robot"]["stationarity"] = {"joint_position_limit_deg": .17}
        run.check_setup(self.config, self.hardware.settings, "pick")

    def test_cycle_does_not_pin_driver_deadlines_or_stationarity(self):
        self.config["robot"]["stationarity"] = {"min_samples": 15}
        self.config["motion"]["timeout_s"] = 200
        run.check_setup(self.config, self.hardware.settings, "pick")

    def test_pick_accepts_lower_configured_speed(self):
        self.config["motion"]["speed_mm_s"] = 20
        self.action("pick")
        self.assertTrue(self.moves)

    def test_pick_rejects_excess_speed_before_any_command(self):
        self.config["motion"]["speed_mm_s"] = 51
        with self.assertRaisesRegex(ValueError, "speed_mm_s"):
            self.action("pick")
        self.assertEqual(self.moves, [])
        self.assertEqual(self.hand_commands, [])

    def test_pick_rejects_invalid_installation_before_any_command(self):
        for key, value in (("min_opening_width_m", .08),
                           ("max_opening_width_m", .09), ("unknown", 1)):
            with self.subTest(key=key):
                self.config["gripper"] = {key: value}
                with self.assertRaisesRegex(ValueError, "gripper|PGI"):
                    run.check_setup(self.config, self.hardware.settings, "pick")
        self.config.pop("gripper")
        self.assertEqual(self.moves, [])
        self.assertEqual(self.hand_commands, [])

    def test_pick_rejects_insufficient_start_clearance(self):
        self.pose[2] = 199.9
        with self.assertRaisesRegex(RuntimeError, "200 mm"):
            self.action("pick")
        self.assertEqual(self.moves, [])
        self.assertEqual(self.hand_commands, [])

    def test_pregrasp_rejection_retreats_with_open_hand(self):
        self.fail_visual = "pregrasp-check"
        with self.assertRaisesRegex(RuntimeError, "pregrasp-check"):
            self.action("pick")
        self.assertEqual(self.moves[-1], "Grasp clearance retreat")
        self.assertEqual(self.hand_commands, [])

    def test_pregrasp_transport_failure_never_requests_retreat(self):
        self.check_pregrasp_failure(URLError("offline"), RuntimeError, "connection failed")

    def test_pregrasp_http_failure(self):
        self.check_pregrasp_failure(HTTPError("https://model.invalid", 503, "", {}, None),
                                    RuntimeError, "HTTP 503")

    def test_pregrasp_timeout(self):
        self.check_pregrasp_failure(TimeoutError("timeout"), TimeoutError, "timeout")

    def test_pregrasp_truncated_rejection(self):
        message = {"content": '{"decision":"abort","reason":"blocked"}'}
        body = {"choices": [{"message": message, "finish_reason": "length"}]}
        self.check_pregrasp_failure(BytesIO(json.dumps(body).encode()), ValueError, "incomplete")

    def test_pregrasp_conflicting_decisions(self):
        message = {"content": '{"decision":"proceed","decision":"abort","reason":"blocked"}'}
        body = {"choices": [{"message": message}]}
        self.check_pregrasp_failure(BytesIO(json.dumps(body).encode()), ValueError, "duplicate")

    def check_pregrasp_failure(self, response, error, message):
        def offline(images, schema, prompt, output):
            if output.stem == "pregrasp-check":
                return request_decision(images, schema, prompt, output)
            return self.decide(images, schema, prompt, output)

        with patch.object(model_api, "decide", side_effect=offline), patch.object(model_api, "build_opener") as build:
            build.return_value.open.side_effect = [response]
            with self.assertRaisesRegex(error, message):
                self.action("pick")
            build.return_value.open.assert_called_once()
        self.assertEqual(self.moves[-1], "Pregrasp descent")
        self.assertEqual(self.hand_commands, [])
        self.assertEqual(session.read(session.state_path(self.settings))["phase"], "FAILED")

    def test_disagreeing_views_never_descend(self):
        with patch.object(run.Cycle, "locate", side_effect=[
            (np.array([525, -55]), 146, 1.2), (np.array([541, -55]), 146, 1.2)
        ]):
            with self.assertRaisesRegex(RuntimeError, "disagrees"):
                self.action("pick")
        self.assertNotIn("Pregrasp descent", self.moves)
        self.assertFalse(self.hand_commands)

    def test_reversed_axis_on_second_view_needs_no_extra_rotation(self):
        xy = np.array([525, -55])
        with patch.object(run.Cycle, "locate", side_effect=[(xy, 30, 1.2), (xy, 211, 1.2)]):
            self.action("pick")
        self.assertEqual(self.moves.count("Grasp alignment"), 1)
        self.assertAlmostEqual(self.pose[5], 30)

    def test_custom_heights_and_target_are_shared_across_actions(self):
        self.hardware.settings.update(object_description="a red carton", grasp={
            "observation_height_mm": 210, "pregrasp_height_mm": 85, "grasp_height_mm": 40,
            "lift_distance_mm": 32, "retreat_margin_mm": 4})
        self.config["gripper"] = dict(min_opening_width_m=.005, max_opening_width_m=.07)
        self.hardware.pgi = run.PGISettings.from_config(self.config)
        for action in ("pick", "place", "home"):
            self.action(action)
        stages = {call.args[3]: round(call.args[5][2], 6) for call in runtime.move.call_args_list}
        for stage, z in (("Object hover observation", 210), ("Grasp centering", 210),
                         ("Pregrasp descent", 85), ("Grasp descent", 40), ("Lift object", 72),
                         ("Place object", 40), ("Postplace retreat", 85), ("Grasp clearance retreat", 214),
                         ("Return home", 250)):
            self.assertEqual(stages[stage], z)
        prompts = [call.args[2] for call in model_api.decide.call_args_list]
        self.assertTrue(all("a red carton" in text for text in prompts))
        self.assertIn("32 mm vertical lift", prompts[-2])
        self.assertNotRegex(" ".join(prompts).lower(), "black|gray|robonix|far left|top center")

    def test_box_outside_calibrated_opening_never_descends(self):
        self.config["gripper"] = {"max_opening_width_m": .04}
        self.hardware.pgi = run.PGISettings.from_config(self.config)
        with self.assertRaisesRegex(ValueError, "does not fit"):
            self.action("pick")
        self.assertEqual(self.moves, [])
        self.assertEqual(self.hand_commands, [])

    def test_invalid_plan_stops_before_preparing_gripper(self):
        for settings in ({"grasp_height_mm": 50}, {"lift_distance_mm": -1}, {"unknown": 0}, None):
            self.hardware.settings["grasp"] = settings
            with self.subTest(settings=settings), self.assertRaises(ValueError):
                self.action("pick")
        self.hardware.prepare_hand.assert_not_called()
        self.assertFalse(self.moves)

    def test_recheck_ambiguous_orientation_and_use_centered_clearance_image(self):
        xy = np.array([525, -55])
        with patch.object(run.Cycle, "locate", side_effect=[
            (xy, 146, 1.15), (xy + 5, 176, 1.1), (xy + 5, 176, 1.1)
        ]), patch.object(model_api, "decide", side_effect=self.decide) as decide:
            self.action("pick")
        self.assertEqual(self.moves.count("Grasp alignment"), 2)
        before = decide.call_args_list[0].args[0][0]
        trace = json.loads((before.parent / "trace.json").read_text())
        centered = next(i for i, row in enumerate(trace)
                        if row["data"].get("purpose") == "Grasp centering")
        self.assertEqual(trace[centered + 1]["data"]["image"], str(before))

    def test_reject_orientation_disagreement_for_clear_edges(self):
        xy = np.array([525, -55])
        with patch.object(run.Cycle, "locate", side_effect=[(xy, 146, 1.16), (xy, 176, 1.1)]):
            with self.assertRaisesRegex(RuntimeError, "orientation"):
                self.action("pick")
        self.assertFalse(self.hand_commands)

    def test_invalid_model_settings_before_place_prevent_release(self):
        picked = self.action("pick")
        self.moves.clear()
        with patch.dict("os.environ", {"VLM_API_KEY": "invalid\nheader"}):
            with self.assertRaisesRegex(RuntimeError, "invalid header"):
                self.action("place")
        self.assertFalse(self.moves)
        self.assertEqual(self.hand_commands, [0])
        placed = self.action("place")
        self.assertEqual(placed["phase"], "PLACED")
        self.assertEqual(placed["xy"], picked["xy"])
        self.assertEqual(self.hand_commands, [0, 1000])

    def test_lost_reply_after_descent_does_not_repeat_descent(self):
        self.action("pick")
        self.moves.clear()

        def lost_reply(*args):
            self.move(*args)
            raise RuntimeError("lost reply")

        with patch.object(runtime, "move", side_effect=lost_reply):
            with self.assertRaisesRegex(RuntimeError, "lost reply"):
                self.action("place")
        with self.assertRaisesRegex(RuntimeError, "expected pose"):
            self.action("place")
        self.assertEqual(self.moves, ["Place object"])
        self.assertEqual(self.hand_commands, [0])

    def test_place_uses_centered_pregrasp_view_as_reference(self):
        with patch.object(model_api, "decide", side_effect=self.decide) as decide:
            self.action("pick")
            self.action("place")
        views = {call.args[3].stem: call.args[0] for call in decide.call_args_list}
        self.assertEqual(views["place-check"][0], views["pregrasp-check"][0])
        self.assertNotEqual(views["place-check"][0], views["initial-target"][0])

    def test_replaced_initial_image_blocks_release(self):
        picked = self.action("pick")
        Path(picked["initial_image"]).write_bytes(b"changed")
        self.moves.clear()
        with self.assertRaisesRegex(RuntimeError, "observation"):
            self.action("place")
        self.assertEqual(self.moves, [])
        self.assertEqual(self.hand_commands, [0])
        self.assertEqual((self.root / "owner").read_text(), picked["task_id"])

    def test_model_abort_does_not_automatically_return_home(self):
        self.action("pick")
        self.fail_visual = "place-check"
        with self.assertRaisesRegex(RuntimeError, "place-check"):
            self.action("place")
        self.assertNotIn("Return home", self.moves)
        with self.assertRaisesRegex(RuntimeError, "Cannot place"):
            self.action("place")
        self.assertEqual(self.hand_commands, [0, 1000])
        self.assertEqual(self.action("home")["phase"], "EMPTY")

    def test_wrong_order_and_repeated_pick_do_not_move(self):
        with self.assertRaisesRegex(RuntimeError, "Cannot"):
            self.action("place")
        self.assertEqual(self.moves, [])
        self.action("pick")
        self.moves.clear()
        for action in ("pick", "home"):
            with self.assertRaisesRegex(RuntimeError, "Cannot"):
                self.action(action)
        self.assertEqual(self.moves, [])
        self.assertEqual(session.read(session.state_path(self.settings))["phase"], "HOLDING")

    def test_lift_verification_failure_never_releases_or_returns_home(self):
        self.fail_visual = "lift-check"
        with self.assertRaisesRegex(RuntimeError, "lift-check"):
            self.action("pick")
        self.assertEqual(self.hand_commands, [0])
        self.assertEqual(self.moves[-1], "Lift object")
        self.assertEqual(session.read(session.state_path(self.settings))["phase"], "FAILED")
        before = list(self.moves)
        for action in ("pick", "place", "home"):
            with self.assertRaisesRegex(RuntimeError, "Cannot|clearance|empty"):
                self.action(action)
        self.assertEqual(self.moves, before)
        self.assertEqual(self.hand_commands, [0])

    def test_continuation_rejects_changed_hardware_or_configuration(self):
        original = self.action("pick")
        for changed in ("pose", "contact", "config", "calibration"):
            with self.subTest(changed=changed):
                session.write(session.state_path(self.settings), original)
                self.pose = original["pose"].copy()
                self.hand = copy.deepcopy(original["hand"])
                self.hardware.session_id = self.hardware_session
                self.hardware.gripper_session = "pgi-session"
                self.config["motion"]["workspace_max_mm"] = [630, 0, 620]
                if changed == "calibration":
                    self.config["_plane"]["offset_mm"] += 1
                elif changed == "pose":
                    self.pose[0] += 2
                elif changed == "contact":
                    self.hand["grip_status_raw"] = 3
                else:
                    self.config["motion"]["workspace_max_mm"] = [630, 0, 619]
                self.moves.clear()
                with self.assertRaises(RuntimeError):
                    self.action("place")
                self.assertEqual(self.moves, [])
                self.assertEqual(self.hand_commands, [0])

    def test_fresh_home_requires_live_clearance_and_empty_gripper(self):
        self.hand["grip_status_raw"] = 2
        with self.assertRaisesRegex(RuntimeError, "empty"):
            self.action("home")
        self.hand["grip_status_raw"] = 1
        self.pose[2] = 60
        with self.assertRaisesRegex(RuntimeError, "clearance"):
            self.action("home")
        self.assertEqual(self.moves, [])
        self.pose[2] = 250
        self.assertEqual(self.action("home")["phase"], "EMPTY")

    def test_cancellation_and_orphaned_worker_do_not_lock_next_pick(self):
        self.cancel.set()
        with self.assertRaises(runtime.CycleCanceled):
            self.action("pick")
        self.assertEqual(self.moves, [])
        path = session.state_path(self.settings)
        self.assertEqual(session.read(path)["phase"], "FAILED")
        previous = session.read(path)
        session.write(path, dict(previous, phase="RUNNING"))
        self.cancel.clear()
        picked = self.action("pick")
        self.assertEqual(picked["phase"], "HOLDING")
        self.assertNotEqual(picked["task_id"], previous["task_id"])

    def test_worker_lock_rejects_concurrent_action(self):
        with session.action_state(self.settings, "pick"):
            with self.assertRaisesRegex(RuntimeError, "Another Nova5 action"):
                with session.action_state(self.settings, "pick"):
                    self.fail("Concurrent worker acquired the journal")


if __name__ == "__main__":
    unittest.main()

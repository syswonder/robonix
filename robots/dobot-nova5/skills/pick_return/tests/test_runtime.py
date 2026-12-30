# SPDX-License-Identifier: MulanPSL-2.0
from email.message import Message
from io import BytesIO, StringIO
import json
import os
from pathlib import Path
from tempfile import TemporaryDirectory
import threading
import traceback
from types import SimpleNamespace
import unittest
from unittest.mock import Mock, patch
from urllib.response import addinfourl

import gripper_pb2
import numpy as np

from nova5_wrist import FRAME, capture_metadata, snapshot_metadata
from pgi_hand.motion import PGISettings, target_from_width
from pick_return import model_api, runtime


class RuntimeTest(unittest.TestCase):
    def test_invalid_api_keys_are_rejected_without_logging_credentials(self):
        schema = Path(model_api.__file__).with_name("vision.schema.json")
        for character in ("\r", "\n", "\r\n", " ", "\t", "\x01", "\x7f", "\u00e9"):
            key = "dummy-secret-prefix" + character + "suffix"
            with self.subTest(character=repr(character)), TemporaryDirectory() as directory, \
                    patch.dict(os.environ, {"VLM_BASE_URL": "https://model.invalid/v1",
                                            "VLM_API_KEY": key}, clear=True), \
                    patch.object(model_api, "Request", side_effect=AssertionError("Must reject before request")) as request:
                log = Path(directory) / "decision.json"
                try:
                    model_api.decide([], schema, "test", log)
                except RuntimeError as error:
                    self.assertEqual(str(error), "VLM_API_KEY contains invalid header characters")
                    self.assertNotIn("dummy-secret-prefix", traceback.format_exc())
                else:
                    self.fail("Invalid API key was accepted")
                request.assert_not_called()
                self.assertFalse(log.exists())

    def test_model_redirects_do_not_forward_credentials(self):
        endpoint = "https://model.invalid/v1/chat/completions"
        schema = Path(model_api.__file__).with_name("vision.schema.json")
        with TemporaryDirectory() as directory, patch.dict(os.environ, {
                "VLM_BASE_URL": "https://model.invalid/v1", "VLM_API_KEY": "dummy-key"}, clear=True):
            log = Path(directory) / "decision.json"
            for code in (301, 302, 303, 307, 308):
                for destination in ("https://other.invalid/", "http://other.invalid/"):
                    with self.subTest(code=code, destination=destination):
                        headers = Message()
                        headers["Location"] = destination
                        response = addinfourl(BytesIO(), headers, endpoint, code)
                        response.msg = "Redirect"
                        unexpected = AssertionError("A redirected request must not be sent")
                        with patch("urllib.request.HTTPSHandler.https_open", side_effect=[response, unexpected]) as https, \
                                patch("urllib.request.HTTPHandler.http_open", side_effect=unexpected) as http:
                            with self.assertRaisesRegex(RuntimeError, f"Model API returned HTTP {code}"):
                                model_api.decide([], schema, "test", log)
                        https.assert_called_once()
                        http.assert_not_called()
                        self.assertEqual(https.call_args.args[0].get_header("Authorization"), "Bearer dummy-key")
                        self.assertFalse(log.exists())

    def test_oversized_response_is_rejected_before_logging(self):
        schema = Path(model_api.__file__).with_name("check.schema.json")
        with TemporaryDirectory() as directory, patch.dict(os.environ, {
                "VLM_BASE_URL": "https://model.invalid/v1", "VLM_API_KEY": "dummy"}, clear=True):
            log = Path(directory) / "log.json"
            with patch.object(model_api, "build_opener") as build:
                build.return_value.open.return_value = BytesIO(b" " * (1024 * 1024 + 1))
                with self.assertRaisesRegex(ValueError, "exceeded"):
                    model_api.decide([], schema, "check", log)
            self.assertFalse(log.exists())

    def test_reject_remote_http_before_request(self):
        with patch.dict(os.environ, {"VLM_BASE_URL": "http://model.invalid", "VLM_API_KEY": "dummy"}):
            with self.assertRaisesRegex(ValueError, "HTTPS"):
                model_api.credentials()

    def test_invalid_model_stops_before_request(self):
        with patch.dict(os.environ, {"VLM_BASE_URL": "https://model.invalid", "VLM_API_KEY": "dummy"}):
            for name in ("", "   ", "invalid\nname", " model"):
                with self.subTest(name=name), patch.dict(os.environ, VLM_MODEL=name):
                    with self.assertRaisesRegex(ValueError, "VLM_MODEL"):
                        model_api.credentials()

    def test_model_success_and_response_format_fallback(self):
        endpoint = "https://model.invalid/v1/chat/completions"
        schema = Path(model_api.__file__).with_name("vision.schema.json")
        body = json.dumps({"choices": [{"message": {"content": '{"decision": "proceed"}'}}]}).encode()
        with TemporaryDirectory() as directory, patch.dict(os.environ, {
                "VLM_BASE_URL": "https://model.invalid/v1", "VLM_API_KEY": "dummy-key"}, clear=True):
            for code in (200, 400, 422):
                with self.subTest(code=code), patch.dict(os.environ):
                    responses = []
                    if code != 200:
                        os.environ["VLM_MODEL"] = "local/vision-test"
                        responses.append(addinfourl(BytesIO(), {}, endpoint, code))
                    responses.append(addinfourl(BytesIO(body), {}, endpoint, 200))
                    for response in responses:
                        response.msg = "Test response"
                    log = Path(directory) / f"decision-{code}.json"
                    with patch("urllib.request.HTTPSHandler.https_open", side_effect=responses) as transport:
                        result = model_api.decide([], schema, "test", log)
                    self.assertEqual(result, {"decision": "proceed"})
                    requests = [json.loads(call.args[0].data) for call in transport.call_args_list]
                    expected = "gpt-6-astra" if code == 200 else "local/vision-test"
                    self.assertEqual({req["model"] for req in requests}, {expected})
                    recorded = json.loads(log.read_text())
                    self.assertEqual(recorded["model"], expected)
                    formats = [req["response_format"]["type"] for req in requests]
                    self.assertEqual(formats, ["json_schema"] if code == 200 else ["json_schema", "json_object"])
                    self.assertEqual(recorded["decision"], result)

    @staticmethod
    def packet(sample):
        return dict(sample, state=dict(capture_idle=True, stationary=True, error=False, mode=5, enabled=True,
                                       joint_speed_deg_s=[0.] * 6),
                    controller_timestamp=1, received_at=runtime.time.monotonic())

    def test_current_arm_requires_six_finite_low_joint_speeds(self):
        client = Mock()
        for speeds in ([], [.01] * 5, [float("nan")] * 6, [-.5] * 6, [.5] * 6):
            sample = self.arm_packets()[0]
            sample["state"].update(joint_speed_deg_s=speeds)
            client.capture_feedback.return_value = [sample]
            with self.assertRaisesRegex(RuntimeError, "speeds within limits"):
                runtime.current_arm(client, threading.Event())

    def test_normal_read_checks_hand_then_takes_one_current_pose(self):
        client = Mock(pose_stability=True)
        client.hand_status.return_value = {"grip_status_raw": 1}
        row = self.packet(dict(sequence=8, flange_pose_mm_deg=[0.] * 6))
        row["state"]["stationary"] = False
        client.capture_feedback.return_value = [row]
        self.assertEqual(runtime.stopped(client), {**row, "hand": client.hand_status.return_value})
        self.assertNotIn("hand", row)
        client.capture_feedback.assert_called_once_with()
        client.hand_status.assert_called_once()

    def test_stop_rechecks_feedback_after_reading_the_gripper(self):
        client = Mock()
        client.hand_status.return_value = {"grip_status_raw": 1}

        def feedback():
            client.hand_status.assert_called_once()
            row = self.arm_packets()[0]
            row["state"].update(stationary=False, joint_speed_deg_s=[.49] * 6)
            return [row]

        client.capture_feedback.side_effect = feedback
        result = runtime.stopped(client, strict=True)
        self.assertEqual(result["hand"]["grip_status_raw"], 1)
        client.capture_feedback.assert_called_once_with()

    def test_observation_uses_exposure_pose_even_if_the_reply_is_delayed(self):
        client = Mock(session_id="arm", calibration=(("config", "setup"),))
        client.capture_feedback.return_value = [self.packet(
            dict(sequence=17, flange_pose_mm_deg=[510, 0, 0, 0, 0, 0]))]
        frame = SimpleNamespace(header=SimpleNamespace(frame_id=FRAME), encoding="bgr8",
                                width=2, height=1, step=6, data=bytes(6))
        call = client.connect.return_value.GetCameraImage.future.return_value
        call.result.return_value.image = frame
        flange = np.eye(4)
        flange[0, 3] = 500.
        capture = capture_metadata({"T_base_flange": flange.tolist(), "capture_stability": {}})
        metadata = snapshot_metadata("arm", "config", "setup")
        with TemporaryDirectory() as folder:
            path = Path(folder) / "observation.png"
            call.trailing_metadata.return_value = metadata + (capture,)
            _, pose, _ = runtime.observe(client, path, np.eye(4), [2, 1], threading.Event())
            self.assertEqual(pose[0], 500.)
            client.capture_feedback.assert_called_once_with()
            for trailers in (metadata, metadata + (capture, capture)):
                call.trailing_metadata.return_value = trailers
                with self.assertRaisesRegex(ValueError, "one measured pose"):
                    runtime.observe(client, path, np.eye(4), [2, 1], threading.Event())

    def test_tcp_command_does_not_apply_the_offset_twice(self):
        config = {"motion": {"enabled": True, "speed_mm_s": 50,
                             "workspace_min_mm": [220, -90, -90],
                             "workspace_max_mm": [630, 0, 620]},
                  "tcp": {"flange_to_tcp_mm_deg": [0, 0, 174, 0, 0, 0]}}
        sample = {"sequence": 5, "flange_pose_mm_deg": [500, -20, 374, 180, 0, 0]}
        client = Mock()
        client.hand_status.return_value = {"position_raw": 1000, "grip_status_raw": 1}
        client.capture_feedback.return_value = [self.packet(sample)]
        arrived = {"sequence": 9, "flange_pose_mm_deg": [520, -20, 374, 180, 0, 0]}
        with patch.object(runtime, "stopped", return_value=self.packet(arrived)) as check_arrival:
            actual = runtime.move(client, config, {"normal": [0, 0, 1], "offset_mm": 118},
                                  "Object hover observation", [500, -20, 200, 180, 0, 0],
                                  [520, -20, 200, 180, 0, 0], threading.Event())
        check_arrival.assert_called_once_with(client)
        self.assertGreater(client.connect.return_value.PosCommand.future.call_args.kwargs["timeout"],
                           runtime.MAX_MOVE_TIMEOUT_S)
        command = list(client.connect.return_value.PosCommand.future.call_args.args[0])[0]
        np.testing.assert_allclose([command.position.x, command.position.y, command.position.z],
                                   [.520, -.020, .200])
        np.testing.assert_allclose(actual[:3], [520, -20, 200])

        # The provider already confirmed arrival. The skill must not impose another sequence rule.
        arrived["sequence"] = sample["sequence"]
        with patch.object(runtime, "stopped", return_value=self.packet(arrived)):
            result = runtime.move(client, config, {"normal": [0, 0, 1], "offset_mm": 118},
                                  "Object hover observation", [500, -20, 200, 180, 0, 0],
                                  [520, -20, 200, 180, 0, 0], threading.Event())
        np.testing.assert_allclose(result[:3], [520, -20, 200])

    def test_cancel_cancels_the_rpc_without_resubmitting(self):
        cancel = threading.Event()
        cancel.set()
        call = Mock()
        with self.assertRaises(runtime.CycleCanceled):
            runtime.await_call(call, cancel)
        call.cancel.assert_called_once()
        call.result.assert_not_called()

    def gripper_info(self):
        return gripper_pb2.GetGripperInfo_Response(
            ok=True, opening_width_range_valid=True, max_opening_width_m=0.080)

    def arm_packets(self, after=None):
        seq = 1 if after is None else after + 1
        return [dict(self.packet(dict(sequence=seq, flange_pose_mm_deg=[0]*6)),
                     controller_timestamp=seq)]

    def test_speed_spike_during_settings_check_blocks_first_write(self):
        client = Mock(pgi=PGISettings())
        device = client.connect.return_value
        device.GetGripperInfo.future.return_value.result.return_value = self.gripper_info()
        client.hand_status.return_value = {"position_raw": 1000, "grip_status_raw": 1}

        def feedback(after=None):
            packets = self.arm_packets(after)
            if client.check_installation.called:
                packets[0]["state"]["joint_speed_deg_s"][0] = .5
            return packets

        client.capture_feedback.side_effect = feedback
        with self.assertRaisesRegex(RuntimeError, "speeds within limits"):
            runtime.hand_move(client, 0, threading.Event())
        device.Move.future.assert_not_called()

    def test_disabled_arm_blocks_motion(self):
        client = Mock()
        row = self.arm_packets()[0]
        row["state"].update(enabled=False, mode=4)
        client.capture_feedback.return_value = [row]
        with self.assertRaisesRegex(RuntimeError, "enabled"):
            runtime.current_arm(client, threading.Event())

    def test_gripper_checks_arm_after_closing_or_opening(self):
        for phase in ("contact", "opened"):
            with self.subTest(phase=phase):
                client = Mock(pgi=PGISettings())
                device = client.connect.return_value
                device.GetGripperInfo.future.return_value.result.return_value = self.gripper_info()
                device.Move.future.return_value.result.return_value = SimpleNamespace(ok=True)
                opening = phase == "opened"
                state = {"position_raw": 1000 if opening else 452, "grip_status_raw": 1 if opening else 2,
                         "configuration": {"target_position_raw": 1000 if opening else 0}}
                client.hand_status.side_effect = [
                    {"position_raw": 980 if opening else 1000, "grip_status_raw": 1}, state, state, state]
                cancel = Mock()
                cancel.is_set.return_value = cancel.wait.return_value = False

                def feedback(after=None):
                    if not device.Move.future.called:
                        return self.arm_packets(after)
                    spike = self.arm_packets(after)[0]
                    spike["state"]["joint_speed_deg_s"][1] = -.51
                    return [spike]

                client.capture_feedback.side_effect = feedback
                with self.assertRaisesRegex(RuntimeError, "speeds within limits"):
                    runtime.hand_move(client, 1000 if opening else 0, cancel)
                device.Move.future.assert_called_once()

    def closing_client(self):
        client = Mock(pgi=PGISettings())
        client.connect.return_value.GetGripperInfo.future.return_value.result.return_value = self.gripper_info()
        client.capture_feedback.side_effect = self.arm_packets
        contact = {"position_raw": 452, "grip_status_raw": 2, "configuration": {"target_position_raw": 0}}
        client.hand_status.side_effect = [
            {"position_raw": 1000, "grip_status_raw": 1}, contact, contact, contact,
        ]
        client.connect.return_value.Move.future.return_value.result.return_value = SimpleNamespace(ok=True)
        return client

    def test_contact_ends_closing_before_the_requested_position(self):
        client = self.closing_client()
        client.check_view.side_effect = [None, ValueError("Wrist observation expired")]
        cancel = Mock()
        cancel.is_set.return_value = cancel.wait.return_value = False
        with patch("sys.stdout", new_callable=StringIO) as output:
            result = runtime.hand_move(client, 0, cancel)
        self.assertEqual(result["position_raw"], 452)
        self.assertEqual(client.hand_status.call_count, 4)
        client.check_view.assert_called_once()
        move = client.connect.return_value.Move.future
        move.assert_called_once()
        request = move.call_args.args[0]
        self.assertEqual(target_from_width(request.opening_width_m), 0)
        self.assertEqual(request.relative_speed, 0)
        self.assertEqual(json.loads(output.getvalue().removeprefix("hand_command ")), {"target_raw": 0})
        client.connect.return_value.GetGripperInfo.future.assert_called_once()
        self.assertEqual([call.args[0] for call in client.connect.call_args_list],
                         ["robonix/primitive/gripper/info", "robonix/primitive/gripper/move"])

    def test_expired_view_before_dispatch_blocks_closing(self):
        client = self.closing_client()
        client.check_view.side_effect = ValueError("Wrist observation expired")
        with self.assertRaisesRegex(ValueError, "expired"):
            runtime.hand_move(client, 0, threading.Event())
        client.connect.return_value.Move.future.assert_not_called()

    def test_single_open_from_contact_or_partial_open(self):
        for status in (1, 2):
            with self.subTest(status=status):
                client = self.closing_client()
                opened = dict(position_raw=1000, grip_status_raw=1, configuration={"target_position_raw": 1000})
                client.hand_status.side_effect = [
                    dict(position_raw=449, grip_status_raw=status), opened, opened, opened]
                runtime.hand_move(client, 1000, threading.Event(), releasing=status == 2)
                move = client.connect.return_value.Move.future
                move.assert_called_once()
                self.assertEqual(target_from_width(move.call_args.args[0].opening_width_m), 1000)
                self.assertEqual(client.hand_status.call_count, 4)

    def test_both_commands_use_the_reported_calibrated_widths(self):
        client = self.closing_client()
        client.pgi = PGISettings(min_opening_width_m=.005, max_opening_width_m=.07)
        device = client.connect.return_value
        info = device.GetGripperInfo.future.return_value.result.return_value
        info.min_opening_width_m, info.max_opening_width_m = .005, .07
        held = runtime.hand_move(client, 0, threading.Event())
        opened = dict(position_raw=1000, grip_status_raw=1, configuration={"target_position_raw": 1000})
        client.hand_status.side_effect = [held, opened, opened, opened]
        runtime.hand_move(client, 1000, threading.Event(), releasing=True)
        self.assertEqual([call.args[0].opening_width_m for call in device.Move.future.call_args_list],
                         [.005, .07])

    def test_invalid_contact_never_causes_another_write(self):
        start = dict(position_raw=1000, grip_status_raw=1)
        held = dict(position_raw=452, grip_status_raw=2, configuration={"target_position_raw": 0})
        for readings, error in (
                ([dict(held, grip_status_raw=1, position_raw=0)], "closing limit"),
                ([dict(held, position_raw=-1)], "closing limit"),
                ([dict(held, configuration={"target_position_raw": 300})], "target readback"),
                ([held, dict(held, grip_status_raw=3)], "remain stable"),
                ([held, held, dict(held, position_raw=449)], "remain stable")):
            with self.subTest(readings=readings):
                client = self.closing_client()
                client.hand_status.side_effect = [start, *readings]
                with self.assertRaisesRegex(RuntimeError, error):
                    runtime.hand_move(client, 0, threading.Event())
                client.connect.return_value.Move.future.assert_called_once()

    def test_installation_change_during_motion_blocks_success(self):
        client = self.closing_client()
        client.check_installation.side_effect = [None, RuntimeError("Settings changed")]
        with self.assertRaisesRegex(RuntimeError, "Settings changed"):
            runtime.hand_move(client, 0, threading.Event())
        client.connect.return_value.Move.future.assert_called_once()

    def test_cancel_after_ack_does_not_retry_or_open(self):
        client = self.closing_client()
        cancel = threading.Event()
        client.wait_idle.side_effect = lambda *_: cancel.set()
        with self.assertRaises(runtime.CycleCanceled):
            runtime.hand_move(client, 0, cancel)
        client.connect.return_value.Move.future.assert_called_once()
        client.hand_status.assert_called_once()

    def test_gripper_timeout_never_reissues_target(self):
        client = self.closing_client()
        with patch.object(runtime, "time") as clock:
            clock.monotonic.side_effect = lambda: 90 if client.wait_idle.called else 0
            with self.assertRaisesRegex(RuntimeError, "Gripper operation timed out"):
                runtime.hand_move(client, 0, threading.Event())
        client.connect.return_value.Move.future.assert_called_once()

    def test_invalid_gripper_metadata_prevents_motion(self):
        info = gripper_pb2.GetGripperInfo_Response
        cases = [
            (info(ok=False, message="Unavailable"), "Gripper metadata unavailable"),
            (info(ok=True, max_opening_width_m=0.080), "opening range"),
            (info(ok=True, opening_width_range_valid=True, max_opening_width_m=0.085), "opening range"),
            (info(ok=True, opening_width_range_valid=True, min_opening_width_m=0.01,
                  max_opening_width_m=0.080), "opening range"),
        ]
        for metadata, message in cases:
            with self.subTest(metadata=metadata):
                client = Mock(pgi=PGISettings())
                client.connect.return_value.GetGripperInfo.future.return_value.result.return_value = metadata
                with self.assertRaisesRegex(RuntimeError, message):
                    runtime.hand_move(client, 0, threading.Event())
                client.hand_status.assert_not_called()
                client.connect.assert_called_once_with("robonix/primitive/gripper/info")
                client.connect.return_value.Move.future.assert_not_called()

    def test_cancel_during_gripper_metadata_request_prevents_motion(self):
        client = Mock()
        cancel = threading.Event()
        call = client.connect.return_value.GetGripperInfo.future.return_value

        def pending(timeout):
            cancel.set()
            raise runtime.grpc.FutureTimeoutError()

        call.result.side_effect = pending
        with self.assertRaises(runtime.CycleCanceled):
            runtime.hand_move(client, 0, cancel)
        call.cancel.assert_called_once()
        client.hand_status.assert_not_called()
        client.connect.return_value.Move.future.assert_not_called()

    def test_rejected_target_is_not_retried(self):
        client = Mock(pgi=PGISettings())
        client.connect.return_value.GetGripperInfo.future.return_value.result.return_value = self.gripper_info()
        client.capture_feedback.side_effect = self.arm_packets
        client.hand_status.return_value = {"position_raw": 1000, "grip_status_raw": 1}
        client.connect.return_value.Move.future.return_value.result.return_value = SimpleNamespace(
            ok=False, message="State changed")
        with self.assertRaisesRegex(RuntimeError, "State changed"):
            runtime.hand_move(client, 0, threading.Event())
        self.assertEqual(client.connect.return_value.Move.future.call_count, 1)


if __name__ == "__main__":
    unittest.main()

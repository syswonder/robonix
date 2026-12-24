#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Unit tests for the Minecraft chat frontend."""
from __future__ import annotations

import json
import os
import socket
import threading
import unittest
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import patch

import grpc
import pilot_pb2
import robonix_contracts_pb2_grpc

from minecraft_chat_bridge.bridge import (
    ChatBridge,
    ChatRequest,
    EVT_FINAL_TEXT,
    EVT_NODE_STATE,
    MAX_SERVER_CHAT,
    ModClient,
    NODE_FAILED,
    NODE_RUNNING,
    main,
    progress_message,
    split_chat_message,
)


class ModServer:
    """Serve one protocol-valid response with the request's generated id."""

    def __init__(self, result: dict[str, object]) -> None:
        self.result = result
        self.request: dict[str, object] = {}
        self.socket = socket.socket()
        self.socket.bind(("127.0.0.1", 0))
        self.socket.listen(1)
        self.port = self.socket.getsockname()[1]
        self.thread = threading.Thread(target=self.serve, daemon=True)

    def serve(self) -> None:
        connection, _ = self.socket.accept()
        with connection:
            with connection.makefile("r", encoding="utf-8") as reader:
                self.request = json.loads(reader.readline())
            response = {"id": self.request["id"], "ok": True, "result": self.result}
            connection.sendall(json.dumps(response).encode("utf-8") + b"\n")
        self.socket.close()

    def __enter__(self) -> "ModServer":
        self.thread.start()
        return self

    def __exit__(self, *args: object) -> None:
        _ = args
        self.thread.join(timeout=2)
        self.socket.close()


class LiaisonServicer(robonix_contracts_pb2_grpc.RobonixSystemLiaisonSubmitServicer):
    """Return one final Pilot event for an integration-style bridge test."""

    def SubmitTask(self, request: pilot_pb2.Task, context: grpc.ServicerContext):
        _ = context
        yield pilot_pb2.PilotEvent(
            event_kind=EVT_FINAL_TEXT,
            session_id=request.session_id,
            final_text=f"Done: {request.text}",
        )


class RecordingMod:
    """Record server-chat output without a running Minecraft client."""

    def __init__(self) -> None:
        self.messages: list[str] = []

    def send_chat(self, message: str) -> None:
        self.messages.append(message)


class ChatFormattingTests(unittest.TestCase):
    def test_mod_client_polls_addressed_messages(self) -> None:
        result = {"messages": [{
            "sender_uuid": "e6b04a70-80e7-4c9a-901f-f18e689b55fc",
            "sender_name": "operator",
            "text": "Explore nearby",
        }]}
        with ModServer(result) as server:
            messages = ModClient("127.0.0.1", server.port).poll_chat()
        self.assertEqual(messages[0].sender_name, "operator")
        self.assertEqual(messages[0].text, "Explore nearby")
        self.assertEqual(server.request["cmd"], "poll_chat")
        self.assertEqual(server.request["limit"], 16)

    def test_bridge_streams_liaison_final_text_back_to_minecraft(self) -> None:
        server = grpc.server(ThreadPoolExecutor(max_workers=1))
        robonix_contracts_pb2_grpc.add_RobonixSystemLiaisonSubmitServicer_to_server(
            LiaisonServicer(), server,
        )
        port = server.add_insecure_port("127.0.0.1:0")
        server.start()
        mod = RecordingMod()
        bridge = ChatBridge(mod, f"127.0.0.1:{port}", set(), 0.25, 5.0)  # type: ignore[arg-type]
        request = ChatRequest("player-uuid", "operator", "Find a chest")
        try:
            bridge._submit(request, False)
        finally:
            bridge.workers.shutdown(wait=True, cancel_futures=True)
            server.stop(0).wait()
        self.assertEqual(mod.messages, ["[Bot → operator] Done: Find a chest"])

    def test_main_defaults_to_disabled_and_validates_env(self) -> None:
        with patch.dict(os.environ, {}, clear=True):
            main()
        with patch.dict(os.environ, {"RBNX_MINECRAFT_CHAT_ENABLED": "2"}, clear=True):
            with self.assertRaisesRegex(ValueError, "must be 0 or 1"):
                main()
        for bad_port in ("0", "70000", "abc"):
            with patch.dict(
                os.environ,
                {"RBNX_MINECRAFT_CHAT_ENABLED": "1", "RBNX_MINECRAFT_MOD_PORT": bad_port},
                clear=True,
            ):
                with self.assertRaisesRegex(ValueError, "1 through 65535"):
                    main()

    def test_handle_enforces_allowlist_empty_hint_abort_rate_limit_and_steer(self) -> None:
        mod = RecordingMod()
        bridge = ChatBridge(mod, "127.0.0.1:50081", {"Operator", "allowed-uuid"}, 0.25, 5.0)  # type: ignore[arg-type]
        bridge.workers.shutdown(wait=True)
        bridge.workers = ThreadPoolExecutor(max_workers=1, thread_name_prefix="minecraft-chat-test")
        try:
            with patch.object(bridge, "_submit") as submit_mock, \
                    patch.object(bridge, "_abort") as abort_mock:
                bridge.handle(ChatRequest("other-uuid", "intruder", "Explore"))
                self.assertEqual(mod.messages[-1], "[Bot → intruder] You do not have permission to control this bot.")
                submit_mock.assert_not_called()

                bridge.handle(ChatRequest("other-uuid", "operator", "   "))
                self.assertIn("Enter a task", mod.messages[-1])

                bridge.handle(ChatRequest("allowed-uuid", "guest", "stop"))

                with patch("minecraft_chat_bridge.bridge.time.monotonic", return_value=10.0):
                    bridge.handle(ChatRequest("allowed-uuid", "guest", "Explore the room"))
                self.assertEqual(mod.messages[-1], "[Bot → guest] Working on it.")

                with patch("minecraft_chat_bridge.bridge.time.monotonic", return_value=10.5):
                    bridge.handle(ChatRequest("allowed-uuid", "guest", "Further left"))
                self.assertEqual(mod.messages[-1], "[Bot → guest] Too many requests. Try again shortly.")

                with patch("minecraft_chat_bridge.bridge.time.monotonic", return_value=12.0):
                    bridge.handle(ChatRequest("allowed-uuid", "guest", "Go right instead"))
                self.assertEqual(mod.messages[-1], "[Bot → guest] Instructions added.")

                bridge.workers.submit(lambda: None).result(timeout=2)
                abort_mock.assert_called_once()
                self.assertEqual(
                    [(call.args[0].text, call.args[1]) for call in submit_mock.call_args_list],
                    [("Explore the room", False), ("Go right instead", True)],
                )
        finally:
            bridge.workers.shutdown(wait=True, cancel_futures=True)

    def test_split_chat_message_preserves_all_text(self) -> None:
        text = "word " * 100
        parts = split_chat_message(text)
        self.assertTrue(parts)
        self.assertTrue(all(0 < len(part) <= MAX_SERVER_CHAT for part in parts))
        self.assertEqual(" ".join(parts), " ".join(text.split()))

    def test_split_chat_message_hard_splits_long_token(self) -> None:
        parts = split_chat_message("x" * 600)
        self.assertEqual([len(part) for part in parts], [256, 256, 88])

    def test_final_text_is_urgent(self) -> None:
        event = pilot_pb2.PilotEvent(event_kind=EVT_FINAL_TEXT, final_text="Done")
        self.assertEqual(progress_message(event), ("Done", True))

    def test_running_node_is_throttled_progress(self) -> None:
        event = pilot_pb2.PilotEvent(
            event_kind=EVT_NODE_STATE,
            node_state=pilot_pb2.RtdlNodeState(
                state=NODE_RUNNING,
                description="Explore the area",
            ),
        )
        self.assertEqual(progress_message(event), ("Running: Explore the area", False))

    def test_warning_async_event_bypasses_progress_throttle(self) -> None:
        event = pilot_pb2.PilotEvent(
            event_kind=EVT_NODE_STATE,
            node_state=pilot_pb2.RtdlNodeState(
                state=NODE_RUNNING,
                description="Found zombie-1 in room-a",
                operator_detail="warning:ZOMBIE_DETECTED",
            ),
        )
        self.assertEqual(
            progress_message(event),
            ("Running: Found zombie-1 in room-a", True),
        )

    def test_failed_node_is_urgent(self) -> None:
        event = pilot_pb2.PilotEvent(
            event_kind=EVT_NODE_STATE,
            node_state=pilot_pb2.RtdlNodeState(
                state=NODE_FAILED,
                description="Navigate to target",
            ),
        )
        self.assertEqual(progress_message(event), ("Step failed: Navigate to target", True))


if __name__ == "__main__":
    unittest.main()

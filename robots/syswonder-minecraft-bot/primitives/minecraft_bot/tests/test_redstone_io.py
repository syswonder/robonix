# SPDX-License-Identifier: MulanPSL-2.0
"""Unit tests for the generic redstone I/O Python library, assets, and whitelist sync."""
from __future__ import annotations

import importlib.util
import json
from pathlib import Path
import sys
import unittest
from unittest.mock import Mock, patch

REPO_ROOT = Path(__file__).resolve().parents[1]
SPEC = importlib.util.spec_from_file_location("redstone_io", REPO_ROOT / "scripts/redstone_io.py")
redstone_io = importlib.util.module_from_spec(SPEC)
sys.modules[SPEC.name] = redstone_io
SPEC.loader.exec_module(redstone_io)


class _FakeConnection:
    def __init__(self, response_bytes: bytes):
        self.response_bytes = response_bytes
        self.sent: list[bytes] = []

    def __enter__(self):
        return self

    def __exit__(self, *_):
        return False

    def sendall(self, data: bytes) -> None:
        self.sent.append(data)

    def makefile(self, mode: str):
        assert mode == "rb"
        outer = self

        class _Stream:
            def __enter__(self):
                return self

            def __exit__(self, *_):
                return False

            def readline(self, limit: int) -> bytes:
                return outer.response_bytes[:limit]

        return _Stream()


class RedstoneIoToolTest(unittest.TestCase):
    def test_client_validation_and_id_mismatch(self):
        with self.assertRaises(ValueError):
            redstone_io.RedstoneClient(port=0)
        with self.assertRaises(ValueError):
            redstone_io.RedstoneClient(port=True)
        with self.assertRaises(ValueError):
            redstone_io.RedstoneClient(timeout=float("nan"))

        client = redstone_io.RedstoneClient(port=25577, timeout=2.0)
        fake_conn = _FakeConnection(b'{"id":"wrong-id","ok":true,"result":{}}\n')
        with patch.object(redstone_io.socket, "create_connection", return_value=fake_conn):
            with self.assertRaisesRegex(RuntimeError, "id mismatch"):
                client.request({"cmd": "redstone_read", "dimension": "minecraft:overworld", "x": 1, "y": 64, "z": 2})

        with patch.object(redstone_io.uuid, "uuid4", return_value="req-1"):
            ok_conn = _FakeConnection(b'{"id":"req-1","ok":true,"result":{"signal":7}}\n')
            with patch.object(redstone_io.socket, "create_connection", return_value=ok_conn):
                result = client.read_signal((1, 64, 2))
        self.assertEqual(result, {"signal": 7})
        sent = json.loads(ok_conn.sent[0].decode("utf-8"))
        self.assertEqual(
            sent,
            {"id": "req-1", "cmd": "redstone_read", "dimension": "minecraft:overworld", "x": 1, "y": 64, "z": 2},
        )

    def test_set_power_and_set_send_expected_payloads(self):
        mock_client = Mock()
        handle = redstone_io.RedstoneIo(mock_client, [3, 65, -4], "minecraft:overworld")
        handle.set_power(9)
        handle.set(True)
        handle.set(False)
        self.assertEqual(
            [call.args[0] for call in mock_client.request.call_args_list],
            [
                {"cmd": "redstone_io_set", "dimension": "minecraft:overworld", "x": 3, "y": 65, "z": -4, "power": 9},
                {"cmd": "redstone_io_set", "dimension": "minecraft:overworld", "x": 3, "y": 65, "z": -4, "powered": True},
                {"cmd": "redstone_io_set", "dimension": "minecraft:overworld", "x": 3, "y": 65, "z": -4, "powered": False},
            ],
        )
        for bad in (-1, 16, True, 3.5, "7"):
            with self.assertRaises(ValueError):
                handle.set_power(bad)
        for bad_bool in (0, 1, "true", None):
            with self.assertRaises(ValueError):
                handle.set(bad_bool)

    def test_pulse_supports_analog_level_and_resets_safely(self):
        handle = redstone_io.RedstoneIo(Mock(), (0, 64, 0))
        handle.set_power = Mock(return_value={"game_time": 100})
        handle.wait_ticks = Mock(return_value={"game_time": 106, "power": 9})
        result = handle.pulse(ticks=6, power=9, timeout=2.0)
        self.assertEqual(result["power"], 9)
        self.assertEqual([call.args[0] for call in handle.set_power.call_args_list], [0, 9, 0])

        with self.assertRaises(ValueError):
            handle.pulse(ticks=4, power=0)
        with self.assertRaises(ValueError):
            handle.pulse(ticks=1, power=15)

        handle.set_power = Mock(return_value={"game_time": 20})
        handle.wait_ticks = Mock(side_effect=[{}, TimeoutError("paused")])
        with self.assertRaisesRegex(TimeoutError, "paused"):
            handle.pulse(ticks=4, power=11, timeout=1.0)
        self.assertEqual([call.args[0] for call in handle.set_power.call_args_list], [0, 11, 0])

        handle.set_power = Mock(side_effect=[{"game_time": 20}, {"game_time": 22}, OSError("reset failed")])
        handle.wait_ticks = Mock(side_effect=[{}, TimeoutError("paused")])
        with patch("sys.stderr"):
            with self.assertRaisesRegex(TimeoutError, "paused"):
                handle.pulse(ticks=4, power=12, timeout=1.0)
        self.assertEqual([call.args[0] for call in handle.set_power.call_args_list], [0, 12, 0])

    def test_wait_input_handles_any_side_specific_side_output_face_and_errors(self):
        handle = redstone_io.RedstoneIo(Mock(), (4, 64, 1))
        handle.get = Mock(
            side_effect=[
                {"facing": "east", "input_signal": 0, "inputs": {"west": 0, "north": 0}},
                {"facing": "east", "input_signal": 8, "inputs": {"west": 8, "north": 0}},
            ]
        )
        with patch.object(redstone_io.time, "sleep"):
            matched = handle.wait_input(min_signal=5, max_signal=10, timeout=1.0, poll_interval=0.01)
        self.assertEqual(matched["input_signal"], 8)

        handle.get = Mock(
            return_value={"facing": "east", "input_signal": 12, "inputs": {"west": 12, "north": 3}}
        )
        matched_side = handle.wait_input(side="west", min_signal=10, timeout=1.0)
        self.assertEqual(matched_side["inputs"]["west"], 12)

        with self.assertRaisesRegex(ValueError, "output face"):
            handle.wait_input(side="east", min_signal=1, timeout=1.0)

        with self.assertRaises(ValueError):
            handle.wait_input(min_signal=10, max_signal=5)

        handle.get = Mock(return_value={"facing": "east", "input_signal": 0, "inputs": {"west": 0}})
        with patch.object(redstone_io.time, "monotonic", side_effect=[0.0, 0.2, 2.0]), patch.object(
            redstone_io.time, "sleep"
        ):
            with self.assertRaisesRegex(TimeoutError, "timed out waiting"):
                handle.wait_input(min_signal=1, timeout=1.0)

    def test_wait_signal_matches_range_and_times_out(self):
        client = Mock()
        client.read_signal.side_effect = [{"signal": 0}, {"signal": 6}]
        with patch.object(redstone_io.time, "sleep"):
            matched = redstone_io.wait_signal(client, (6, 64, 1), min_signal=4, max_signal=8, timeout=1.0)
        self.assertEqual(matched["signal"], 6)

        client.read_signal.side_effect = None
        client.read_signal.return_value = {"signal": 1}
        with patch.object(redstone_io.time, "monotonic", side_effect=[0.0, 2.0]), patch.object(
            redstone_io.time, "sleep"
        ):
            with self.assertRaisesRegex(TimeoutError, "timed out waiting for signal"):
                redstone_io.wait_signal(client, (6, 64, 1), min_signal=5, timeout=1.0)

    def test_wait_signal_supports_explicit_analog_output_field_and_cli_flag(self):
        client = Mock()
        client.read_signal.side_effect = [
            {"block": "minecraft:composter", "signal": 0, "analog_output": 2},
            {"block": "minecraft:composter", "signal": 0, "analog_output": 4},
        ]
        with patch.object(redstone_io.time, "sleep"):
            matched = redstone_io.wait_signal(
                client, (7, 64, 1), min_signal=4, max_signal=8, timeout=1.0, field="analog_output"
            )
        self.assertEqual(matched["analog_output"], 4)
        self.assertEqual(matched["signal"], 0)

        client.read_signal.side_effect = None
        client.read_signal.return_value = {"block": "minecraft:stone", "signal": 0, "analog_output": None}
        with self.assertRaisesRegex(ValueError, "no 'analog_output' value"):
            redstone_io.wait_signal(client, (7, 64, 1), min_signal=1, timeout=1.0, field="analog_output")

        with self.assertRaisesRegex(ValueError, "field must be one of"):
            redstone_io.wait_signal(client, (7, 64, 1), field="unknown_field")

        fake_client = Mock()
        with patch.object(redstone_io, "RedstoneClient", return_value=fake_client), patch.object(
            redstone_io, "wait_signal", return_value={"analog_output": 5}
        ) as mock_wait, patch.object(
            sys,
            "argv",
            ["redstone_io.py", "wait-signal", "--pos", "7", "64", "1", "--field", "analog_output", "--min-signal", "4"],
        ), patch("builtins.print"):
            redstone_io.main()
        self.assertEqual(mock_wait.call_args.kwargs["field"], "analog_output")
        self.assertEqual(mock_wait.call_args.kwargs["min_signal"], 4)

    def test_assets_translations_and_semantic_whitelist_sync(self):
        blockstate_path = (
            REPO_ROOT / "src/main/resources/assets/robonix_minecraft/blockstates/redstone_io.json"
        )
        blockstate = json.loads(blockstate_path.read_text(encoding="utf-8"))
        variants = blockstate["variants"]
        self.assertEqual(len(variants), 96)
        for facing in ("north", "south", "west", "east", "up", "down"):
            for power in range(16):
                key = f"facing={facing},power={power}"
                self.assertIn(key, variants)
                expected_model = (
                    "robonix_minecraft:block/redstone_io"
                    if power == 0
                    else "robonix_minecraft:block/redstone_io_on"
                )
                self.assertEqual(variants[key]["model"], expected_model)

        for rel in (
            "src/main/resources/assets/robonix_minecraft/models/block/redstone_io.json",
            "src/main/resources/assets/robonix_minecraft/models/block/redstone_io_on.json",
            "src/main/resources/assets/robonix_minecraft/models/item/redstone_io.json",
            "src/main/resources/data/robonix_minecraft/loot_tables/blocks/redstone_io.json",
        ):
            self.assertTrue((REPO_ROOT / rel).is_file(), rel)

        en_us = json.loads(
            (REPO_ROOT / "src/main/resources/assets/robonix_minecraft/lang/en_us.json").read_text(encoding="utf-8")
        )
        zh_cn = json.loads(
            (REPO_ROOT / "src/main/resources/assets/robonix_minecraft/lang/zh_cn.json").read_text(encoding="utf-8")
        )
        self.assertIn("block.robonix_minecraft.redstone_io", en_us)
        self.assertIn("block.robonix_minecraft.redstone_io", zh_cn)

        obs_factory = (
            REPO_ROOT / "src/main/java/com/robonix/minecraftmod/ObservationFactory.java"
        ).read_text(encoding="utf-8")
        driver = (REPO_ROOT / "minecraft_mod_driver/driver.py").read_text(encoding="utf-8")
        self.assertIn('"robonix_minecraft:redstone_io"', obs_factory)
        self.assertIn('"robonix_minecraft:redstone_io"', driver)


if __name__ == "__main__":
    unittest.main()

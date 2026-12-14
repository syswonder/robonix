# SPDX-License-Identifier: MulanPSL-2.0
"""Offline checks for paired model replay."""
import asyncio
from contextlib import redirect_stdout
import io
import json
import unittest
from unittest.mock import AsyncMock, patch

import replay_grasps as replay
from vlm_verifier import vlm


class ReplayTests(unittest.IsolatedAsyncioTestCase):
    async def test_both_modes_receive_identical_frames_and_no_labels(self):
        models = [vlm.VlmConfig("http://localhost", "secret", "test", mode=m) for m in ("jev", "vlm")]
        images = {key: {"front": key.encode()} for key in ("before", *replay.EXPECTED)}
        results = [{"passed": True}, {"passed": False}, {"passed": False}, vlm.InsufficientEvidence()]
        judge = AsyncMock(side_effect=[v for result in results for v in (result, result)])
        output = io.StringIO()
        with patch.object(vlm, "judge", judge), redirect_stdout(output):
            self.assertEqual(await replay.replay(models, images), 0)
        rows = [json.loads(line) for line in output.getvalue().splitlines()]
        self.assertEqual(len(rows), 8)
        self.assertNotIn("secret", output.getvalue())
        for i, row in enumerate(rows):
            self.assertEqual(row["mode"], models[i % 2].mode)
            self.assertEqual(row["expected"], row["actual"])
            self.assertEqual(judge.await_args_list[i].args[1:], (
                replay.TARGET, images["before"], images[row["case"]]))

    async def test_errors_are_not_abstentions(self):
        for error, expected in [(asyncio.TimeoutError(), "timeout"), (ValueError(), "unavailable"),
                                (RuntimeError(), "unavailable")]:
            with patch.object(vlm, "judge", side_effect=error):
                self.assertEqual(await replay.evaluate(None, {}, {}), expected)

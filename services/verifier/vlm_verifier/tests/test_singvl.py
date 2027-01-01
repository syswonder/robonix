# SPDX-License-Identifier: MulanPSL-2.0
"""Local Jev contract tests. The default suite runs without Torch, CUDA or a checkpoint."""
import asyncio
import base64
import io
import json
import os
import unittest
from unittest.mock import AsyncMock, Mock, patch

import httpx
from PIL import Image

from robonix_api import Err, Ok
from vlm_verifier import service, vlm
from vlm_verifier.singvl import inference


LOCAL = {"mode": "jev", "backend": "local", "model": "inclusionAI/SingVL_S1_4B"}
ACTION = dict(target_contract_id="robonix/skill/pick/pick", target_description="Pick up the cup",
              target_args={"object_name": "cup"}, target_provider_id="pick",
              target_output={"success": True})


def jpeg(value):
    buf = io.BytesIO()
    Image.new("L", (8, 8), value).save(buf, "JPEG")
    return buf.getvalue()


def answer(choice):
    return {"answers": {"result": {"type": "choice", "choice": choice}}}


class LocalJevTests(unittest.IsolatedAsyncioTestCase):
    def test_local_configuration_never_resolves_remote_credentials(self):
        with patch.object(vlm, "catalog_from_env", side_effect=AssertionError), \
                patch.object(vlm, "resolve_first_usable", side_effect=AssertionError):
            cfg = vlm.VlmConfig.parse(LOCAL)
            self.assertFalse(cfg.requires_key)
            self.assertEqual(cfg.backend, "local")
            self.assertEqual(cfg.optimization, "auto")
            for mode in ("auto", "none", "orin"):
                self.assertEqual(vlm.VlmConfig.parse(dict(LOCAL, optimization=mode)).optimization, mode)
            for change in ({"mode": "vlm"}, {"model": "other"}, {"api_key": "unused"},
                           {"base_url": "http://localhost"}, {"model_path": "relative"},
                           {"optimization": "typo"}, {"optimization": None},
                           {"backend": "remote", "optimization": "auto"},
                           {"backend": "typo"}, {"backend": "remote", "model_path": "/tmp"}):
                with self.subTest(change=change), self.assertRaises(ValueError):
                    vlm.VlmConfig.parse({**LOCAL, **change})

    def test_cuda_optimization_selection(self):
        torch = Mock()
        with patch.dict("sys.modules", torch=torch):
            torch.cuda.get_device_capability.return_value = (8, 7)
            self.assertFalse(inference.orin_candidate("none"))
            torch.cuda.get_device_capability.assert_not_called()
            self.assertTrue(inference.orin_candidate("auto"))
            self.assertTrue(inference.orin_candidate("orin"))
            torch.cuda.get_device_capability.return_value = (8, 9)
            self.assertFalse(inference.orin_candidate("auto"))
            with self.assertRaisesRegex(inference.SetupError, "sm_87"):
                inference.orin_candidate("orin")
            torch.cuda.is_bf16_supported.return_value = False
            with self.assertRaisesRegex(inference.SetupError, "BF16"):
                inference.orin_candidate("none")
            torch.cuda.is_available.return_value = False
            with self.assertRaisesRegex(inference.SetupError, "CUDA"):
                inference.orin_candidate("auto")

    def test_lifecycle_releases_model_and_fails_closed_on_reinit(self):
        self.addCleanup(service.shutdown)
        with patch.object(inference, "SingVL") as constructor:
            cfg = {"vlm": {**LOCAL, "model_path": "/models/singvl", "optimization": "none"}}
            self.assertIsInstance(service.init(cfg), Ok)
            constructor.assert_called_once_with("/models/singvl", "none")
            constructor.side_effect = RuntimeError("no CUDA")
            self.assertIsInstance(service.init(cfg), Err)
            constructor.return_value.close.assert_called_once()
            self.assertIsNone(service._config)
            self.assertIsNone(service._local_model)

    async def test_same_instructions_choices_and_order_as_remote_jev(self):
        before = {"head": jpeg(10), "wrist": jpeg(30)}
        after = {"head": jpeg(20), "wrist": jpeg(40)}
        remote = vlm.VlmConfig.parse({"mode": "jev", "base_url": "https://example.org",
                                      "model": "test", "api_key": "unused"})
        client = AsyncMock()
        post = client.__aenter__.return_value.post
        post.return_value = httpx.Response(200, json=answer("success"),
                                           request=httpx.Request("POST", remote.base_url))
        with patch.object(httpx, "AsyncClient", return_value=client):
            expected = await vlm.judge(remote, ACTION, before, after)
        wire = post.call_args.kwargs["json"]
        local = AsyncMock()
        local.predict.return_value = answer("success")
        with patch.object(httpx, "AsyncClient", side_effect=AssertionError):
            actual = await vlm.judge(vlm.VlmConfig.parse(LOCAL), ACTION, before, after,
                                     local_model=local)
        self.assertEqual(actual, expected)
        payload = local.predict.call_args.args[0]
        self.assertEqual(payload["questions"], wire["questions"])
        self.assertEqual(payload["state"], [
            part if isinstance(part, str) else base64.b64decode(part["image_url"]["url"].split(",")[1])
            for part in wire["state"]
        ])
        state, questions, images = inference.prepare_inputs(payload)
        self.assertEqual(state.splitlines(), [
            p if isinstance(p, str) else "<image>" for p in wire["state"]
        ])
        self.assertEqual(questions, wire["questions"])
        self.assertEqual([i.getpixel((0, 0))[0] for i in images], [10, 20, 30, 40])

    async def test_outcomes_and_errors_do_not_trigger_http(self):
        cfg = vlm.VlmConfig.parse(LOCAL)
        model = AsyncMock()
        frames = {"cam": jpeg(10)}
        with patch.object(httpx, "AsyncClient", side_effect=AssertionError):
            model.predict.return_value = answer("failure")
            self.assertFalse((await vlm.judge(cfg, ACTION, frames, frames, local_model=model))["passed"])
            for choice, error in (("uncertain", vlm.InsufficientEvidence), ("bad", RuntimeError)):
                model.predict.return_value = answer(choice)
                with self.assertRaises(error):
                    await vlm.judge(cfg, ACTION, frames, frames, local_model=model)
            model.predict.side_effect = RuntimeError("device unavailable")
            for backend in (None, model):
                with self.assertRaises(RuntimeError):
                    await vlm.judge(cfg, ACTION, frames, frames, local_model=backend)

    def test_reject_extra_views_and_injected_image_markers(self):
        for parts in ([jpeg(1)] * 6, ["untrusted <image>", jpeg(1), jpeg(2)]):
            with self.assertRaises(ValueError):
                inference.prepare_inputs({"state": parts})

    async def test_worker_runs_outside_event_loop(self):
        import threading

        engine = Mock()
        engine.predict.side_effect = lambda *args: (threading.get_ident(), {})
        with patch.object(inference, "load_model", return_value=(engine, "none")):
            model = inference.SingVL(None)
        try:
            request = {"state": [jpeg(1), jpeg(2)], "questions": {}}
            ids = await asyncio.gather(model.predict(request), model.predict(request))
            self.assertEqual(ids[0], ids[1])
            self.assertNotEqual(ids[0], threading.get_ident())
        finally:
            with patch.dict("sys.modules", torch=Mock()):
                model.close()

    async def test_three_cameras_fail_before_capture_only_for_local(self):
        data = {**ACTION, "phase": "before", "verifier_args": {"camera_provider_ids": ["a", "b", "c"]}}
        req = service.Verify_Request(call_id="views", args_json=json.dumps(data))
        capture = AsyncMock(return_value=jpeg(1))
        remote = vlm.VlmConfig("http://localhost", "", "test")
        with patch.object(service.CAMERAS, "capture", capture), \
                patch.object(service.camera, "save_verification_frame"), \
                patch.object(service, "_before_images", {}):
            with patch.object(service, "_config", vlm.VlmConfig.parse(LOCAL)):
                with self.assertRaisesRegex(ValueError, "two cameras"):
                    await service.verify(req)
                capture.assert_not_awaited()
                self.assertFalse(service._before_images)
            with patch.object(service, "_config", remote):
                self.assertTrue((await service.verify(req)).passed)
                self.assertEqual(capture.await_count, 3)

    async def test_timeout_does_not_free_an_active_gpu_slot(self):
        import threading

        started, finish = threading.Event(), threading.Event()

        def predict(*args):
            started.set()
            finish.wait(5)
            return answer("failure"), {}

        with patch.object(inference, "load_model", return_value=(Mock(predict=predict), "none")):
            model = inference.SingVL(None)
        request = {"state": [jpeg(1), jpeg(2)], "questions": {}}
        try:
            first = asyncio.create_task(model.predict(request))
            self.assertTrue(await asyncio.to_thread(started.wait, 2))
            first.cancel()
            with self.assertRaises(asyncio.CancelledError):
                await first
            second = asyncio.create_task(model.predict(request))
            await asyncio.sleep(0)
            with self.assertRaisesRegex(RuntimeError, "busy"):
                await model.predict(request)
            finish.set()
            self.assertEqual(await second, answer("failure"))
        finally:
            finish.set()
            with patch.dict("sys.modules", torch=Mock()):
                model.close()

    @unittest.skipUnless(os.getenv("SINGVL_ORIN_TEST") == "1", "requires Jetson Orin and setup")
    async def test_graph_replay_refreshes_pixels_and_handles_new_prompts(self):
        await self.check_images("orin")

    @unittest.skipUnless(os.getenv("SINGVL_NATIVE_TEST") == "1", "requires a BF16 CUDA GPU and setup")
    async def test_native_inference(self):
        await self.check_images("none")

    async def check_images(self, optimization):
        def color(name):
            buf = io.BytesIO()
            Image.new("RGB", (224, 224), name).save(buf, "JPEG")
            return buf.getvalue()

        model = inference.SingVL(None, optimization)
        self.addCleanup(model.close)
        self.assertEqual(model.optimization, optimization)
        for index, images in enumerate([("red", "blue"), ("blue", "red"), ("red", "blue"), ("blue", "red")]):
            prefix = ("", "", "Comparison. ", "Image comparison. ")[index]
            result = await model.predict({
                "state": [color(c) for c in images],
                "questions": {"result": {"type": "choice", "instructions": prefix + "Which image is red?",
                                         "criteria": {"first": "The first image", "second": "The second image"}}},
            })
            self.assertEqual(result["answers"]["result"]["choice"],
                             "first" if images[0] == "red" else "second")

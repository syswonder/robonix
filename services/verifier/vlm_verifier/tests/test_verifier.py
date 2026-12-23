"""Package-local tests; run with unittest discover after build."""
import asyncio
import json
import os
from pathlib import Path
import stat
import tempfile
import threading
import unittest
from contextlib import ExitStack
from types import SimpleNamespace
from unittest.mock import AsyncMock, Mock, patch

try:
    import yaml
except ImportError:  # The verifier runtime ships PyYAML via robonix-api.
    yaml = None

import httpx

from vlm_verifier import camera, core, vlm


def envelope(provider="wrist"):
    return dict(target_provider_id="pick", target_contract_id="robonix/skill/pick/pick",
                target_description="Pick up the red bottle",
                target_args={"object_name": "red bottle"}, target_output={"success": True},
                verifier_args={"camera_provider_id": provider})


class ParsingTests(unittest.TestCase):

    def _catalog(self, **fields):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "models.json"
        model = {
            "id": "test/vision", "provider": "vllm", "model": "test-vl",
            "base_url": "http://127.0.0.1:9999/v1", "features": {"vision": True},
            "protocol": "openai-chat", "api_key_env": "TEST_KEY",
            "latency_p95_ms": 100, **fields,
        }
        path.write_text(json.dumps({"models": [model]}), encoding="utf-8")
        return patch.dict(os.environ, {
            "ROBONIX_LLM_CATALOG": str(path), "TEST_KEY": "secret",
            "OPENROUTER_API_KEY": "or-secret",
        })
    def test_wrist_camera_prompt_recognizes_partial_opposing_jaws(self):
        """Accept valid wrist-camera evidence without requiring the full gripper."""
        prompt = vlm.SYSTEM_PROMPT
        self.assertIn("wrist-mounted camera", prompt)
        self.assertIn("two opposing jaw tips", prompt)
        self.assertIn("do not require the complete gripper body", prompt)
        self.assertIn("without two identifiable opposing jaws is insufficient", prompt)

    def test_vlm_context_preserves_target_and_output_as_separate_fields(self):
        context = json.loads(vlm.describe_context(envelope()))
        for key in ("target_contract_id", "target_description", "target_args",
                    "target_provider_id", "target_output"):
            self.assertEqual(context[key], envelope()[key])

    def test_context_json_or_string(self):
        for value in ({}, [], "original text", None):
            data = envelope()
            data["target_output"] = value
            self.assertEqual(core.parse_envelope(json.dumps(data))["target_output"], value)

    def test_missing_fields_and_invalid_envelope(self):
        """Check missing fields and invalid envelope."""
        for field in envelope():
            data = envelope()
            del data[field]
            with self.subTest(field=field), self.assertRaises(ValueError):
                core.parse_envelope(json.dumps(data))
        for raw in ("[]", "null", "{", "{}"):
            with self.assertRaises(ValueError):
                core.parse_envelope(raw)

    def test_missing_camera_is_rejected(self):
        for args in ({}, None, {"camera_provider_id": " "}, {"camera_provider_id": 1},
                     {"camera_provider_ids": []}, {"camera_provider_ids": "head"},
                     {"camera_provider_ids": ["head", " "]},
                     {"camera_provider_ids": ["head", " head "]},
                     {"camera_provider_id": "head", "camera_provider_ids": ["wrist"]}):
            data = envelope()
            data["verifier_args"] = args
            with self.assertRaises(ValueError):
                core.parse_envelope(json.dumps(data))

    def test_single_and_multiple_camera_configuration(self):
        self.assertEqual(core.camera_provider_ids({"camera_provider_id": " wrist "}), ["wrist"])
        self.assertEqual(core.camera_provider_ids({"camera_provider_ids": [" head ", "wrist"]}),
                         ["head", "wrist"])

    def test_strict_verdict(self):
        """Check strict verdict."""
        for verdict in (True, False):
            self.assertEqual(vlm.parse_verdict(json.dumps(
                {"observable": True, "passed": verdict, "detail": " evidence "})),
                {"passed": verdict, "detail": "evidence"})
        for raw in ('{"observable":true,"passed":"false","detail":"x"}',
                    '{"observable":true,"passed":1,"detail":"x"}',
                    '{"observable":true,"passed":true,"detail":""}',
                    '{"observable":true,"passed":false,"detail":null}',
                    '{"observable":true,"passed":true,"passed":false,"detail":"x"}',
                    '{"observable":true,"passed":true,"detail":"x","confidence":1}',
                    '{"observable":"true","passed":false,"detail":"x"}',
                    '{"observable":false,"passed":true,"detail":"x"}',
                    '{"passed":true,"detail":"x"}',
                    '[]', 'null', 'not json', '```json\n{}\n```'):
            with self.subTest(raw=raw), self.assertRaises(ValueError):
                vlm.parse_verdict(raw)

    def test_unobservable_verdict_is_not_a_rejection(self):
        with self.assertRaises(vlm.InsufficientEvidence) as caught:
            vlm.parse_verdict(json.dumps({"observable": False, "passed": False,
                                         "detail": "occluded; secret-model-content"}))
        self.assertNotIn("secret-model-content", str(caught.exception))

    def test_vlm_configuration(self):
        """Check vlm configuration."""
        valid = dict(base_url="http://localhost:123/v1/", api_key="secret", model="vision")
        with patch.dict(os.environ, {"ROBONIX_LLM_CATALOG": ""}, clear=False):
            self.assertEqual(vlm.VlmConfig.parse(valid).base_url, "http://localhost:123/v1")
            for key in valid:
                invalid = dict(valid, **{key: ""})
                with self.assertRaises(ValueError):
                    vlm.VlmConfig.parse(invalid)
            for url in ("file:///x", "http://user:secret@host/v1", "https://host/v1?key=secret"):
                with self.assertRaises(ValueError):
                    vlm.VlmConfig.parse(dict(valid, base_url=url))

    def test_vlm_configuration_from_catalog(self):
        with self._catalog(base_url="http://127.0.0.1:9999/v1/"):
            config = vlm.VlmConfig.parse(None)
        self.assertEqual(config.base_url, "http://127.0.0.1:9999/v1")
        self.assertEqual(config.model, "test-vl")
        self.assertEqual(config.api_key, "secret")
        self.assertEqual(config.mode, "vlm")

    def test_keyless_catalog_target_is_allowed(self):
        with self._catalog(id="local/keyless", model="local", api_key_env=None):
            config = vlm.VlmConfig.parse(None)
        self.assertEqual(config.api_key, "")
        self.assertFalse(config.requires_key)

    def test_catalog_url_is_validated(self):
        with self._catalog(base_url="https://user:pw@host/v1?key=secret"), self.assertRaises(ValueError):
            vlm.VlmConfig.parse(None)

    def test_explicit_vlm_wins_over_catalog(self):
        with self._catalog():
            config = vlm.VlmConfig.parse({
                "base_url": "http://explicit.example/v1", "api_key": "explicit-key",
                "model": "explicit-model",
            })
        self.assertEqual(config.base_url, "http://explicit.example/v1")
        self.assertEqual(config.model, "explicit-model")
        self.assertEqual(config.api_key, "explicit-key")

    def test_explicit_vlm_ignores_a_broken_catalog(self):
        with patch.dict(
            os.environ,
            {"ROBONIX_LLM_CATALOG": "/nonexistent/catalog.yaml"},
            clear=False,
        ):
            config = vlm.VlmConfig.parse(
                {
                    "base_url": "http://explicit.example/v1",
                    "api_key": "explicit-key",
                    "model": "explicit-model",
                }
            )
        self.assertEqual(config.base_url, "http://explicit.example/v1")
        self.assertEqual(config.model, "explicit-model")

    def test_vlm_model_can_select_a_catalog_id(self):
        with self._catalog():
            config = vlm.VlmConfig.parse({"model": "test/vision"})
        self.assertEqual(config.base_url, "http://127.0.0.1:9999/v1")
        self.assertEqual(config.model, "test-vl")

    def test_vlm_model_without_catalog_is_an_error(self):
        with patch.dict(os.environ, {"ROBONIX_LLM_CATALOG": ""}, clear=False):
            with self.assertRaises(ValueError):
                vlm.VlmConfig.parse({"model": "test/vision"})

    def test_jev_configuration_from_catalog(self):
        jev = {
            "id": "jev/vision", "model": "typesafe/jev-1.14",
            "base_url": "https://openrouter.ai/api/alpha/",
            "protocol": "openrouter-decisions",
            "api_key_env": "OPENROUTER_API_KEY",
        }
        with self._catalog(**jev):
            config = vlm.VlmConfig.parse({"mode": "jev"})
        self.assertEqual(config.base_url, "https://openrouter.ai/api/alpha")
        self.assertEqual(config.model, "typesafe/jev-1.14")
        self.assertEqual(config.api_key, "or-secret")
        self.assertEqual(config.mode, "jev")
        with self._catalog(**jev):
            config = vlm.VlmConfig.parse({"mode": "jev", "model": "jev/vision"})
        self.assertEqual(config.mode, "jev")

    def test_catalog_protocol_must_match_mode(self):
        with self._catalog():
            with self.assertRaisesRegex(ValueError, "does not support catalog protocol"):
                vlm.VlmConfig.parse({"mode": "jev", "model": "test/vision"})
            with self.assertRaisesRegex(ValueError, "openrouter-decisions"):
                vlm.VlmConfig.parse({"mode": "jev"})
        with self._catalog(
            id="jev/vision", model="typesafe/jev-1.14",
            base_url="https://openrouter.ai/api/alpha",
            protocol="openrouter-decisions",
        ):
            with self.assertRaisesRegex(ValueError, "openai-chat"):
                vlm.VlmConfig.parse(None)
            with self.assertRaisesRegex(ValueError, "does not support catalog protocol"):
                vlm.VlmConfig.parse({"model": "jev/vision"})

    @unittest.skipIf(yaml is None, "PyYAML is not installed")
    def test_vlm_block_is_optional_in_config_spec(self):
        spec = yaml.safe_load(
            (Path(__file__).resolve().parent.parent / "config.spec").read_text(
                encoding="utf-8"
            )
        )
        self.assertNotIn("required", spec)
        self.assertNotIn("required", spec["properties"]["vlm"])

    def test_exact_camera_resolution(self):
        """Check exact camera resolution."""
        atlas = Mock()
        cap = SimpleNamespace(provider_id="wrist", contract_id=camera.RGB_CONTRACT)
        atlas.find_capability.return_value = [cap]
        self.assertIs(camera.resolve_camera(atlas, "verifier", "wrist"),
                      atlas.connect_channel.return_value)
        atlas.find_capability.assert_called_once_with(
            contract_id=camera.RGB_CONTRACT, transport="ros2", provider_id="wrist")
        atlas.connect_channel.assert_called_once_with(
            consumer_id="verifier", provider_id="wrist", contract_id=camera.RGB_CONTRACT,
            transport="ros2")
        for caps in ([], [cap, cap], [SimpleNamespace(provider_id="front", contract_id=camera.RGB_CONTRACT)]):
            atlas.find_capability.return_value = caps
            atlas.connect_channel.reset_mock()
            with self.assertRaises(RuntimeError):
                camera.resolve_camera(atlas, "verifier", "wrist")
            atlas.connect_channel.assert_not_called()

    def test_capture_closes_connection_that_returns_after_timeout(self):
        release = threading.Event()
        channel = Mock()
        atlas = Mock()
        atlas.find_capability.return_value = [
            SimpleNamespace(provider_id="wrist", contract_id=camera.RGB_CONTRACT),
        ]

        def connect(**kwargs):
            if not release.wait(timeout=10):
                raise RuntimeError("capture did not time out")
            return channel

        atlas.connect_channel.side_effect = connect
        pool = camera.CameraPool(lambda: atlas, "verifier")

        async def capture():
            try:
                with self.assertRaises(asyncio.TimeoutError):
                    await pool.capture("wrist")
                atlas.connect_channel.assert_called_once()
            finally:
                release.set()

        qos = SimpleNamespace(
            QoSProfile=Mock(), ReliabilityPolicy=SimpleNamespace(BEST_EFFORT=1),
            DurabilityPolicy=SimpleNamespace(VOLATILE=1),
        )
        with patch.dict("sys.modules", {"rclpy.qos": qos}):
            asyncio.run(capture())
        channel.subscribe.assert_not_called()
        channel.close.assert_called_once()
        pool.close()
        channel.close.assert_called_once()

    def test_color_conversion(self):
        """Check color conversion."""
        import io
        from PIL import Image as PillowImage
        for encoding, pixel in (("rgb8", [255, 0, 0]), ("bgr8", [0, 0, 255])):
            msg = SimpleNamespace(height=4, width=4, encoding=encoding, step=12, data=pixel * 16)
            jpeg = camera.encode_jpeg(msg)
            decoded = PillowImage.open(io.BytesIO(jpeg)).getpixel((0, 0))
            self.assertGreater(decoded[0], 240)
            self.assertLess(decoded[2], 10)
        with self.assertRaises(ValueError):
            camera.encode_jpeg(SimpleNamespace(encoding=""))

    def test_verification_frame_is_private_and_call_id_is_sanitized(self):
        """Save the exact model JPEG without permitting call-id path traversal."""
        jpeg = bytes([255, 216, 255, 217])
        with tempfile.TemporaryDirectory() as directory:
            with patch.dict(os.environ, {"SCRIBE_LOG_DIR": directory}):
                path = camera.save_verification_frame("2:0/../../secret", jpeg)
            self.assertEqual(path.parent, Path(directory) / "vlm_verifier-frames")
            self.assertNotIn("/", path.name)
            self.assertIn("2_0_.._.._secret", path.name)
            self.assertEqual(path.read_bytes(), jpeg)
            self.assertEqual(stat.S_IMODE(path.stat().st_mode), 0o600)


    def test_padding_and_invalid_image_shapes(self):
        """Check padding and invalid image shapes."""
        padded = SimpleNamespace(height=2, width=2, encoding="rgb8", step=8,
                                 data=([255, 0, 0] * 2 + [0, 0]) * 2)
        self.assertTrue(camera.encode_jpeg(padded).startswith(bytes([255, 216])))
        for bad in (
            SimpleNamespace(height=2, width=2, encoding="rgb8", step=5, data=[0] * 10),
            SimpleNamespace(height=2, width=2, encoding="rgb8", step=6, data=[0] * 11),
            SimpleNamespace(height=2, width=2, encoding="16UC1", step=4, data=[0] * 8),
        ):
            with self.assertRaises(ValueError):
                camera.encode_jpeg(bad)


class JevTests(unittest.IsolatedAsyncioTestCase):
    async def test_decision_request_and_fail_closed_outcomes(self):
        config = vlm.VlmConfig.parse({
            "mode": "jev",
            "base_url": "https://openrouter.example/api/alpha",
            "model": "typesafe/jev-1.14",
            "api_key": "test-key",
        })
        self.assertEqual(config.mode, "jev")

        async def judge(choice, answer_type="choice"):
            response = httpx.Response(200, json={
                "answers": {"result": {"type": answer_type, "choice": choice}},
            }, request=httpx.Request("POST", config.base_url + "/decisions"))
            client = AsyncMock()
            client.__aenter__.return_value.post.return_value = response
            with patch.object(vlm.httpx, "AsyncClient", return_value=client):
                try:
                    return await vlm.judge(config, envelope(), {"wrist": b"before"}, {"wrist": b"after"})
                finally:
                    request = client.__aenter__.return_value.post.call_args
                    self.assertEqual(request.args, (config.base_url + "/decisions",))
                    state = request.kwargs["json"]["state"]
                    self.assertIn("Pick up the red bottle", state[0])
                    self.assertIn("BEFORE", state[1])
                    self.assertIn("AFTER", state[3])
                    self.assertEqual(state[2]["image_url"]["url"], "data:image/jpeg;base64,YmVmb3Jl")
                    self.assertEqual(state[4]["image_url"]["url"], "data:image/jpeg;base64,YWZ0ZXI=")

        self.assertTrue((await judge("success"))["passed"])
        self.assertEqual(await judge("failure"), {"passed": False, "detail": ""})
        with self.assertRaises(vlm.InsufficientEvidence):
            await judge("uncertain")
        with self.assertRaisesRegex(RuntimeError, "Jev request or response unavailable"):
            await judge("success", answer_type="noul")
        with self.assertRaisesRegex(RuntimeError, "Jev request or response unavailable"):
            await judge("unrecognized")

    async def test_decision_call_records_openrouter_usage(self):
        config = vlm.VlmConfig.parse({
            "mode": "jev",
            "base_url": "https://openrouter.example/api/alpha",
            "model": "typesafe/jev-1.14",
            "api_key": "test-key",
        })
        response = httpx.Response(200, json={
            "model": "typesafe/jev-1.14-20261014",
            "provider": "TypeSafe",
            "answers": {"result": {"type": "choice", "choice": "success"}},
            "usage": {
                "input_tokens": 475, "output_tokens": 74, "cost": 0.00002,
                "input_tokens_details": {"cached_tokens": 32},
            },
        }, request=httpx.Request("POST", config.base_url + "/decisions"))
        client = AsyncMock()
        client.__aenter__.return_value.post.return_value = response
        with tempfile.TemporaryDirectory() as directory:
            with patch.dict(os.environ, {"ROBONIX_LLM_METRICS_DIR": directory}):
                with patch.object(vlm.httpx, "AsyncClient", return_value=client):
                    result = await vlm.judge(
                        config, envelope(), {"wrist": b"before"}, {"wrist": b"after"})
            [path] = list(Path(directory).glob("vlm_verifier-*.jsonl"))
            text = path.read_text(encoding="utf-8")
        record = json.loads(text)
        self.assertTrue(result["passed"])
        self.assertEqual((record["consumer"], record["operation"]),
                         ("vlm_verifier", "judge"))
        self.assertEqual((record["host"], record["model"]),
                         ("openrouter.example", "typesafe/jev-1.14"))
        self.assertEqual(record["provider_model"], "typesafe/jev-1.14-20261014")
        self.assertEqual((record["status"], record["http_status"], record["attempts"]),
                         ("ok", 200, 1))
        self.assertEqual(
            (record["input_tokens"], record["output_tokens"],
             record["cached_input_tokens"]),
            (475, 74, 32),
        )
        self.assertNotIn("test-key", text)

    async def test_decision_http_error_is_recorded(self):
        config = vlm.VlmConfig.parse({
            "mode": "jev",
            "base_url": "https://openrouter.example/api/alpha",
            "model": "typesafe/jev-1.14",
            "api_key": "test-key",
        })
        response = httpx.Response(
            429, json={"error": {"message": "rate limited"}},
            request=httpx.Request("POST", config.base_url + "/decisions"))
        client = AsyncMock()
        client.__aenter__.return_value.post.return_value = response
        with tempfile.TemporaryDirectory() as directory:
            with patch.dict(os.environ, {"ROBONIX_LLM_METRICS_DIR": directory}):
                with patch.object(vlm.httpx, "AsyncClient", return_value=client):
                    with self.assertRaisesRegex(RuntimeError, "Jev HTTP status 429"):
                        await vlm.judge(
                            config, envelope(), {"wrist": b"before"}, {"wrist": b"after"})
            [path] = list(Path(directory).glob("vlm_verifier-*.jsonl"))
            record = json.loads(path.read_text(encoding="utf-8"))
        self.assertEqual((record["status"], record["http_status"]), ("http_error", 429))
        self.assertIsNone(record["input_tokens"])

    def test_decisions_without_endpoint_or_catalog_is_an_error(self):
        with patch.dict(os.environ, {"ROBONIX_LLM_CATALOG": ""}, clear=False):
            with self.assertRaisesRegex(ValueError, "ROBONIX_LLM_CATALOG is unset"):
                vlm.VlmConfig.parse({
                    "model": "typesafe/jev-1.14", "mode": "jev",
                })


class VlmModeRequestTests(unittest.IsolatedAsyncioTestCase):
    async def test_vlm_mode_uses_the_shared_client_and_keeps_image_labels(self):
        config = vlm.VlmConfig.parse({
            "mode": "vlm",
            "base_url": "https://vlm.example/v1",
            "model": "m",
            "api_key": "k",
        })
        captured = {}

        class Response:
            status_code = 200
            text = ""

            def json(self):
                return {
                    "model": "m",
                    "choices": [{
                        "message": {
                            "content": '{"observable":true,"passed":true,"detail":"ok"}'
                        }
                    }],
                }

        class Client:
            async def __aenter__(self):
                return self

            async def __aexit__(self, *_args):
                return None

            async def post(self, url, *, headers, json):
                captured.update(url=url, headers=headers, body=json)
                return Response()

        with patch("robonix_api.llm.client._http_client", return_value=Client()):
            result = await vlm.judge(
                config, envelope(), {"wrist": b"before"}, {"wrist": b"after"}
            )
        self.assertTrue(result["passed"])
        self.assertEqual(captured["url"], "https://vlm.example/v1/chat/completions")
        self.assertEqual(captured["headers"]["Authorization"], "Bearer k")
        parts = captured["body"]["messages"][1]["content"]
        self.assertIn("Pick up the red bottle", parts[0]["text"])
        self.assertEqual(parts[1]["text"].split(";")[0], "BEFORE capability execution")
        self.assertEqual(parts[2]["image_url"]["url"], "data:image/jpeg;base64,YmVmb3Jl")
        self.assertEqual(parts[3]["text"].split(";")[0], "AFTER capability execution")
        self.assertEqual(parts[4]["image_url"]["url"], "data:image/jpeg;base64,YWZ0ZXI=")


class RequestTests(unittest.IsolatedAsyncioTestCase):
    async def test_outcomes_and_original_context(self):
        """Check outcomes and original context."""
        for passed in (True, False):
            observe = AsyncMock(return_value=b"image")
            evaluate = AsyncMock(return_value={"passed": passed, "detail": "visible evidence"})
            result = await core.verify("call", json.dumps(envelope()), observe, evaluate)
            self.assertIs(result["passed"], passed)
            observe.assert_awaited_once_with("wrist")
            evaluate.assert_awaited_once_with(envelope(), {"wrist": b"image"})

    async def test_insufficient_evidence_keeps_a_safe_unavailable_reason(self):
        with self.assertRaisesRegex(RuntimeError, "unavailable.*insufficient visual evidence") as caught:
            await core.verify("call", json.dumps(envelope()), AsyncMock(return_value=b"image"),
                              AsyncMock(side_effect=vlm.InsufficientEvidence("secret-model-content")))
        self.assertNotIn("secret-model-content", str(caught.exception))

    async def test_multiple_cameras_are_captured_concurrently_and_keep_identity(self):
        entered = set()
        both = asyncio.Event()

        async def observe(provider):
            entered.add(provider)
            if len(entered) == 2:
                both.set()
            await asyncio.wait_for(both.wait(), 1)
            return provider.encode()

        data = envelope()
        data["verifier_args"] = {"camera_provider_ids": ["head", "wrist"]}
        evaluate = AsyncMock(return_value={"passed": True, "detail": "visible"})
        await core.verify("call", json.dumps(data), observe, evaluate)
        evaluate.assert_awaited_once_with(data, {"head": b"head", "wrist": b"wrist"})

    async def test_camera_failure_cancels_other_captures_and_skips_model(self):
        entered = asyncio.Event()
        stopped = asyncio.Event()

        async def observe(provider):
            if provider == "missing":
                await entered.wait()
                raise RuntimeError("camera missing")
            entered.set()
            try:
                await asyncio.sleep(60)
            finally:
                stopped.set()

        data = envelope()
        data["verifier_args"] = {"camera_provider_ids": ["missing", "head"]}
        evaluate = AsyncMock()
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await core.verify("call", json.dumps(data), observe, evaluate)
        self.assertTrue(stopped.is_set())
        evaluate.assert_not_called()

    async def test_observation_failure_skips_model_and_redacts(self):
        """Check observation failure skips model and redacts."""
        observe = AsyncMock(side_effect=RuntimeError("secret-key"))
        evaluate = AsyncMock()
        with self.assertRaisesRegex(RuntimeError, "unavailable") as caught:
            await core.verify("call", json.dumps(envelope()), observe, evaluate)
        self.assertNotIn("secret-key", str(caught.exception))
        evaluate.assert_not_called()

    async def test_timeouts_are_errors(self):
        """Check timeouts are errors."""
        for observe, evaluate in (
            (AsyncMock(side_effect=asyncio.TimeoutError), AsyncMock()),
            (AsyncMock(return_value=b"image"), AsyncMock(side_effect=asyncio.TimeoutError)),
        ):
            with self.assertRaisesRegex(RuntimeError, "unavailable"):
                await core.verify("call", json.dumps(envelope()), observe, evaluate)

    async def test_concurrent_requests_keep_images_separate(self):
        """Check concurrent requests keep images separate."""
        async def observe(provider):
            await asyncio.sleep(0.01 if provider == "a" else 0)
            return provider.encode()

        async def evaluate(context, images):
            provider = context["verifier_args"]["camera_provider_id"]
            self.assertEqual(images, {provider: provider.encode()})
            return {"passed": True, "detail": provider}

        results = await asyncio.gather(*(
            core.verify(p, json.dumps(envelope(p)), observe, evaluate) for p in ("a", "b")))
        self.assertEqual([r["detail"] for r in results], ["a", "b"])

    async def test_cancellation_propagates(self):
        """Check cancellation propagates."""
        entered = asyncio.Event()
        stopped = asyncio.Event()

        async def observe(provider):
            entered.set()
            try:
                await asyncio.sleep(60)
            finally:
                stopped.set()

        task = asyncio.create_task(core.verify("call", json.dumps(envelope()), observe, AsyncMock()))
        await entered.wait()
        task.cancel()
        with self.assertRaises(asyncio.CancelledError):
            await task
        self.assertTrue(stopped.is_set())

    async def test_timeout_budgets(self):
        """Check timeout budgets."""
        original = asyncio.wait_for
        budgets = []

        async def track(awaitable, timeout):
            budgets.append(timeout)
            return await original(awaitable, timeout)

        with patch("vlm_verifier.core.asyncio.wait_for", side_effect=track):
            await core.verify("call", json.dumps(envelope()), AsyncMock(return_value=b"x"),
                              AsyncMock(return_value={"passed": True, "detail": "x"}))
        self.assertEqual(budgets, [50, 5, 40])


class ServicePhaseTests(unittest.IsolatedAsyncioTestCase):
    def setUp(self):
        from vlm_verifier import service
        self.service = service
        self.cache = {}
        self.config = vlm.VlmConfig("http://localhost/v1", "test-secret", "fake-vision")
        self.capture = AsyncMock(return_value=b"image")
        self.judge = AsyncMock(return_value={"passed": True, "detail": "visible"})
        stack = ExitStack()
        self.addCleanup(stack.close)
        for target, name, value in ((service, "_config", self.config),
                                    (service, "_before_images", self.cache),
                                    (service, "CAMERAS", SimpleNamespace(capture=self.capture)),
                                    (service.vlm, "judge", self.judge),
                                    (service.camera, "save_verification_frame", Mock(return_value=Path("frame.jpg")))):
            stack.enter_context(patch.object(target, name, value))

    async def request(self, phase, provider="wrist", call_id="call", cameras=None):
        data = envelope(provider)
        data["phase"] = phase
        if cameras is not None:
            data["verifier_args"] = {"camera_provider_ids": cameras}
        return await self.service.verify(self.service.Verify_Request(call_id=call_id, args_json=json.dumps(data)))

    async def test_before_and_after_send_one_ordered_pair(self):
        self.capture.side_effect = [b"before", b"after"]
        self.assertTrue((await self.request("before")).passed)
        self.judge.assert_not_called()
        self.assertTrue((await self.request("after")).passed)
        self.assertEqual(self.judge.call_args.args[2:], ({"wrist": b"before"}, {"wrist": b"after"}))
        self.judge.assert_awaited_once()
        self.assertFalse(self.cache)

    async def test_multiple_camera_pairs_are_labelled_and_kept_separate(self):
        self.capture.side_effect = [b"head-before", b"wrist-before", b"head-after", b"wrist-after"]
        await self.request("before", cameras=["head", "wrist"])
        await self.request("after", cameras=["head", "wrist"])
        self.assertEqual(self.judge.call_args.args[2:], (
            {"head": b"head-before", "wrist": b"wrist-before"},
            {"head": b"head-after", "wrist": b"wrist-after"}))
        self.assertFalse(self.cache)

    async def test_changed_camera_list_cannot_consume_another_view(self):
        await self.request("before", cameras=["head", "wrist"])
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("after", cameras=["head"])
        self.judge.assert_not_called()

    async def test_unobservable_after_consumes_before_without_returning_a_verdict(self):
        await self.request("before")
        self.judge.side_effect = vlm.InsufficientEvidence()
        with self.assertRaisesRegex(RuntimeError, "unavailable.*insufficient visual evidence"):
            await self.request("after")
        self.assertFalse(self.cache)

    async def test_missing_duplicate_mismatched_and_consumed_before_fail_closed(self):
        with self.assertRaises(ValueError):
            await self.request(None)
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("after")
        await self.request("before")
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("before")
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("after", "other")
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("after")
        self.judge.assert_not_called()

    async def test_pending_cache_is_bounded_and_expired_images_are_removed(self):
        now = self.service.time.monotonic()
        self.cache.update({str(i): (now, {}, {"wrist": b"image"}) for i in range(64)})
        await self.request("before")
        self.assertEqual(len(self.cache), 64)
        self.assertNotIn("0", self.cache)
        self.assertIn("call", self.cache)
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("after", call_id="0")
        self.cache.clear()
        self.cache.update({str(i): (float("-inf"), {}, {"wrist": b"image"}) for i in range(64)})
        await self.request("before")
        self.assertEqual(list(self.cache), ["call"])
        self.judge.assert_not_called()

    async def test_pending_camera_bytes_are_bounded(self):
        with patch.object(self.service, "MAX_PENDING_BYTES", 8):
            await self.request("before", call_id="first")
            await self.request("before", call_id="second")
        self.assertEqual(list(self.cache), ["second"])
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("after", call_id="first")
        self.judge.assert_not_called()

    async def test_expired_before_makes_after_unavailable(self):
        await self.request("before")
        created, context, images = self.cache["call"]
        self.cache["call"] = (created - self.service.BEFORE_TTL - 1, context, images)
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("after")
        self.assertFalse(self.cache)
        self.judge.assert_not_called()

    async def test_duplicate_before_preserves_original_images(self):
        self.capture.side_effect = [b"original", b"replacement", b"after"]
        await self.request("before")
        with self.assertRaisesRegex(RuntimeError, "unavailable"):
            await self.request("before")
        await self.request("after")
        self.assertEqual(self.judge.call_args.args[2:],
                         ({"wrist": b"original"}, {"wrist": b"after"}))

    async def test_oversized_camera_set_does_not_evict_pending_images(self):
        with patch.object(self.service, "MAX_PENDING_BYTES", 8):
            await self.request("before", call_id="first")
            with self.assertRaisesRegex(RuntimeError, "unavailable"):
                await self.request("before", call_id="second", cameras=["head", "wrist"])
        self.assertEqual(list(self.cache), ["first"])
        self.judge.assert_not_called()


if __name__ == "__main__":
    unittest.main()

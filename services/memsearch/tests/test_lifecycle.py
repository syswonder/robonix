from __future__ import annotations

import importlib.util
import json
import os
import sys
import tempfile
import types
import unittest
import uuid
from pathlib import Path
from unittest.mock import patch


PACKAGE_ROOT = Path(__file__).resolve().parents[1]
SERVICE_PATH = PACKAGE_ROOT / "memsearch_service" / "service.py"
sys.path.insert(0, str(PACKAGE_ROOT.parents[1] / "pylib" / "robonix-api"))
import robonix_api.llm


class _Ok:
    pass


class _Err:
    def __init__(self, message: str) -> None:
        self.message = message


class _Service:
    def __init__(self, **_kwargs) -> None:
        pass

    @staticmethod
    def mcp(_contract_id: str):
        return lambda fn: fn

    @staticmethod
    def on_init(fn):
        return fn

    @staticmethod
    def run() -> None:
        return None


class _String:
    def __init__(self, data: str = "") -> None:
        self.data = data


class _Empty:
    pass


class _ScribeLogger:
    @staticmethod
    def install_stdlib_bridge(*_args, **_kwargs) -> None:
        return None

    @staticmethod
    def info(*_args, **_kwargs) -> None:
        return None


def _load_service():
    observed_threads: list[str | None] = []

    def configure_onnxruntime() -> None:
        observed_threads.append(os.environ.get("MEMSEARCH_ONNX_THREADS"))

    robonix_api = types.ModuleType("robonix_api")
    robonix_api.__path__ = [
        str(PACKAGE_ROOT.parents[1] / "pylib" / "robonix-api" / "robonix_api")
    ]
    robonix_api.Service = _Service
    robonix_api.Ok = _Ok
    robonix_api.Err = _Err
    robonix_api.scribe_logger = _ScribeLogger

    std_msgs_mcp = types.ModuleType("std_msgs_mcp")
    std_msgs_mcp.Empty = _Empty
    std_msgs_mcp.String = _String

    onnx_compat = types.ModuleType("memsearch_service.onnx_compat")
    onnx_compat.configure_onnxruntime = configure_onnxruntime

    module_name = f"memsearch_service._lifecycle_test_{uuid.uuid4().hex}"
    spec = importlib.util.spec_from_file_location(module_name, SERVICE_PATH)
    if spec is None or spec.loader is None:
        raise RuntimeError(f"cannot load {SERVICE_PATH}")
    module = importlib.util.module_from_spec(spec)
    with patch.dict(
        sys.modules,
        {
            "robonix_api": robonix_api,
            "std_msgs_mcp": std_msgs_mcp,
            "memsearch_service.onnx_compat": onnx_compat,
        },
    ):
        spec.loader.exec_module(module)
    return module, observed_threads


def _run_init(module, memsearch_cls, cfg: dict):
    memsearch = types.ModuleType("memsearch")
    memsearch.MemSearch = memsearch_cls
    with patch.dict(sys.modules, {"memsearch": memsearch}):
        return module.init(cfg)


class _WorkingMemSearch:
    instances = []

    def __init__(self, **kwargs) -> None:
        self.kwargs = kwargs
        self.index_calls = 0
        self.__class__.instances.append(self)

    async def index(self) -> None:
        self.index_calls += 1


class _FailingIndexMemSearch(_WorkingMemSearch):
    async def index(self) -> None:
        raise OSError("index unavailable")


class _FailingConstructionMemSearch:
    def __init__(self, **_kwargs) -> None:
        raise PermissionError("database is not writable")


class MilvusException(Exception):
    pass


class _ServerDiesOnceMemSearch(_WorkingMemSearch):
    """The first instance's milvus-lite server is gone by the first search."""

    async def search(self, _query: str, top_k: int):
        if self is self.__class__.instances[0]:
            raise MilvusException("Cannot invoke RPC on closed channel!")
        return [{"content": "the beacon is alpha-7"}][:top_k]


class MemoryLifecycleTest(unittest.TestCase):
    def setUp(self) -> None:
        _WorkingMemSearch.instances.clear()

    def test_driver_config_wins_over_environment_and_builds_index(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            configured_memory = root / "configured-memory"
            configured_db = root / "configured.db"
            module, observed_threads = _load_service()
            with patch.dict(
                os.environ,
                {
                    "AGENT_MEMORY_DIR": str(root / "environment-memory"),
                    "AGENT_MILVUS_URI": str(root / "environment.db"),
                    "MEMSEARCH_ONNX_THREADS": "9",
                },
            ):
                result = _run_init(
                    module,
                    _WorkingMemSearch,
                    {
                        "memory_dir": str(configured_memory),
                        "milvus_uri": str(configured_db),
                        "onnx_threads": 3,
                    },
                )

            self.assertIsInstance(result, _Ok)
            self.assertEqual(module.MEMORY_DIR, str(configured_memory.resolve()))
            self.assertEqual(module.MILVUS_URI, str(configured_db.resolve()))
            self.assertEqual(observed_threads, ["3"])
            self.assertEqual(len(_WorkingMemSearch.instances), 1)
            backend = _WorkingMemSearch.instances[0]
            self.assertEqual(backend.kwargs["paths"], [str(configured_memory.resolve())])
            self.assertEqual(backend.kwargs["milvus_uri"], str(configured_db.resolve()))
            self.assertEqual(backend.index_calls, 1)

    def test_environment_values_remain_compatibility_fallbacks(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            environment_memory = root / "environment-memory"
            environment_db = root / "environment.db"
            module, observed_threads = _load_service()
            with patch.dict(
                os.environ,
                {
                    "AGENT_MEMORY_DIR": str(environment_memory),
                    "AGENT_MILVUS_URI": str(environment_db),
                    "MEMSEARCH_ONNX_THREADS": "4",
                },
            ):
                result = _run_init(module, _WorkingMemSearch, {})

            self.assertIsInstance(result, _Ok)
            self.assertEqual(module.MEMORY_DIR, str(environment_memory.resolve()))
            self.assertEqual(module.MILVUS_URI, str(environment_db.resolve()))
            self.assertEqual(observed_threads, ["4"])

    def test_search_reopens_the_store_when_its_server_has_gone(self) -> None:
        import asyncio

        with tempfile.TemporaryDirectory() as tmp:
            module, _ = _load_service()
            _run_init(module, _ServerDiesOnceMemSearch, {
                "memory_dir": str(Path(tmp) / "memory"),
                "milvus_uri": str(Path(tmp) / "memory.db"),
            })
            out = asyncio.run(module.search(_String("beacon")))

            self.assertIn("alpha-7", out.data)
            self.assertEqual(len(_ServerDiesOnceMemSearch.instances), 2)
            self.assertEqual(_ServerDiesOnceMemSearch.instances[1].index_calls, 1)

    def test_index_failure_returns_err_and_does_not_publish_backend(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            module, _ = _load_service()
            result = _run_init(
                module,
                _FailingIndexMemSearch,
                {
                    "memory_dir": str(Path(tmp) / "memory"),
                    "milvus_uri": str(Path(tmp) / "memory.db"),
                },
            )

            self.assertIsInstance(result, _Err)
            self.assertIn("index unavailable", result.message)
            self.assertIsNone(module.mem)
            self.assertIsNone(module.MEMORY_DIR)
            self.assertIsNone(module.MILVUS_URI)

    def test_backend_construction_failure_returns_err(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            module, _ = _load_service()
            result = _run_init(
                module,
                _FailingConstructionMemSearch,
                {
                    "memory_dir": str(Path(tmp) / "memory"),
                    "milvus_uri": str(Path(tmp) / "memory.db"),
                },
            )

            self.assertIsInstance(result, _Err)
            self.assertIn("database is not writable", result.message)
            self.assertIsNone(module.mem)

    def test_catalog_errors_fail_before_backend_construction(self) -> None:
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            catalog = root / "models.json"
            missing_key = json.dumps({"models": [{
                "id": "keyed", "provider": "test", "model": "local",
                "base_url": "http://127.0.0.1:8000/v1", "api_key_env": "COMPACT_TEST_KEY",
            }]})
            for body, expected in ((None, "FileNotFoundError"),
                                   ("{", "JSONDecodeError"), (missing_key, "COMPACT_TEST_KEY")):
                if body is not None:
                    catalog.write_text(body, encoding="utf-8")
                with self.subTest(body=body), patch.dict(os.environ, {
                    "ROBONIX_LLM_CATALOG": str(catalog),
                    "COMPACT_TEST_KEY": "",
                }):
                    module, _ = _load_service()
                    result = _run_init(module, _WorkingMemSearch, {
                        "memory_dir": str(root / "memory"),
                        "milvus_uri": str(root / "memory.db"),
                    })
                    self.assertIsInstance(result, _Err)
                    self.assertIn(expected, result.message)
                    self.assertIsNone(module.mem)
                    self.assertEqual(_WorkingMemSearch.instances, [])

    def test_compact_records_the_usage_of_its_request(self) -> None:
        import asyncio
        import json

        sys.path.insert(0, str(PACKAGE_ROOT.parents[1] / "pylib" / "robonix-api"))
        self.addCleanup(sys.path.remove, sys.path[0])
        from robonix_api.llm import metrics  # noqa: PLC0415

        class Response:
            status_code = 200

            @staticmethod
            def json() -> dict:
                return {"choices": [{"message": {"content": "summary"}}],
                        "usage": {"prompt_tokens": 7, "completion_tokens": 2}}

            def raise_for_status(self) -> None:
                return None

        class Client:
            def __init__(self, **_kwargs) -> None:
                pass

            async def __aenter__(self):
                return self

            async def __aexit__(self, *_exc) -> None:
                return None

            async def post(self, url, *, headers, json):
                self.__class__.sent = (url, headers["Authorization"], json["model"])
                return Response()

        class Store:
            @staticmethod
            def query(filter_expr: str):
                return [{"content": "the beacon is alpha-7"}]

        class Backend:
            store = Store()
            indexed: list = []

            async def index_file(self, path) -> None:
                self.indexed.append(path)

        httpx = types.ModuleType("httpx")
        httpx.AsyncClient = Client
        compact_module = types.ModuleType("memsearch.compact")
        compact_module.COMPACT_PROMPT = "{chunks}"
        with tempfile.TemporaryDirectory() as tmp:
            module, _ = _load_service()
            module.mem = Backend()
            module.MEMORY_DIR = tmp
            env = {"VLM_BASE_URL": "https://api.example.com/v1", "VLM_API_KEY": "k",
                   "VLM_MODEL": "m", metrics.DIRECTORY_ENV: tmp}
            with patch.dict(os.environ, env), patch.dict(
                sys.modules, {"httpx": httpx, "memsearch.compact": compact_module}
            ):
                out = asyncio.run(module.compact(_Empty()))
            [record] = [json.loads(line) for line in
                        (Path(tmp) / f"memsearch-{os.getpid()}.jsonl").read_text().splitlines()]
            summary = (Path(tmp) / "memory").glob("*.md")
            self.assertIn("summary", next(summary).read_text())

        self.assertIn("compacted successfully", out.data)
        self.assertEqual(Client.sent,
                         ("https://api.example.com/v1/chat/completions", "Bearer k", "m"))
        self.assertEqual(len(Backend.indexed), 1)
        self.assertEqual((record["status"], record["input_tokens"], record["output_tokens"]),
                         ("ok", 7, 2))

    def test_keyless_compact_omits_the_authorization_header(self) -> None:
        import asyncio

        from robonix_api.llm import metrics  # noqa: PLC0415

        class Response:
            status_code = 200

            @staticmethod
            def json() -> dict:
                return {"choices": [{"message": {"content": "summary"}}]}

            def raise_for_status(self) -> None:
                return None

        class Client:
            headers: dict | None = None

            def __init__(self, **_kwargs) -> None:
                pass

            async def __aenter__(self):
                return self

            async def __aexit__(self, *_exc) -> None:
                return None

            async def post(self, url, *, headers, json):
                Client.headers = headers
                return Response()

        class Store:
            @staticmethod
            def query(filter_expr: str):
                return [{"content": "the beacon is alpha-7"}]

        class Backend:
            store = Store()

            async def index_file(self, path) -> None:
                return None

        httpx = types.ModuleType("httpx")
        httpx.AsyncClient = Client
        compact_module = types.ModuleType("memsearch.compact")
        compact_module.COMPACT_PROMPT = "{chunks}"
        with tempfile.TemporaryDirectory() as tmp:
            module, _ = _load_service()
            module.mem = Backend()
            module.MEMORY_DIR = tmp
            with patch.dict(os.environ, {metrics.DIRECTORY_ENV: tmp}), patch.dict(
                sys.modules, {"httpx": httpx, "memsearch.compact": compact_module}
            ):
                asyncio.run(
                    module._compact("https://local.example/v1", "", "m", "openai-chat")
                )
        self.assertEqual(Client.headers, {"Content-Type": "application/json"})

    def test_start_hook_does_not_kill_database_holders(self) -> None:
        manifest = (PACKAGE_ROOT / "package_manifest.yaml").read_text(encoding="utf-8")
        self.assertNotIn("fuser", manifest)
        self.assertNotIn("stale milvus lock", manifest)


_ENV_KEYS = (
    "ROBONIX_LLM_CATALOG",
    "VLM_BASE_URL",
    "VLM_API_KEY",
    "VLM_MODEL",
    "OPENAI_BASE_URL",
    "OPENAI_API_KEY",
    "OPENAI_MODEL",
)


class CompactConfigTests(unittest.TestCase):

    def _catalog(self, **fields):
        directory = tempfile.TemporaryDirectory()
        self.addCleanup(directory.cleanup)
        path = Path(directory.name) / "models.json"
        model = {
            "id": "test/summarizer", "provider": "vllm", "model": "test-summarizer",
            "base_url": "http://127.0.0.1:9999/v1", "features": {"json_object": True},
            "latency_p95_ms": 100, **fields,
        }
        path.write_text(json.dumps({"models": [model]}), encoding="utf-8")
        return patch.dict(os.environ, {"ROBONIX_LLM_CATALOG": str(path), "TEST_KEY": "secret"})
    def setUp(self):
        self.config = _load_service()[0]._compact_config
        for key in _ENV_KEYS:
            os.environ.pop(key, None)

    def tearDown(self):
        for key in _ENV_KEYS:
            os.environ.pop(key, None)

    def test_legacy_vlm_env(self):
        os.environ["VLM_BASE_URL"] = "https://legacy.example.com/v1"
        os.environ["VLM_API_KEY"] = "legacy"
        os.environ["VLM_MODEL"] = "legacy-model"
        self.assertEqual(
            self.config(),
            {
                "base_url": "https://legacy.example.com/v1",
                "api_key": "legacy",
                "model": "legacy-model",
                "protocol": "openai-chat",
                "requires_key": True,
            },
        )

    def test_endpoint_alone_keeps_the_legacy_config(self):
        with self._catalog(api_key_env="TEST_KEY"), patch.dict(os.environ, {
            "VLM_BASE_URL": "https://legacy.invalid/v1", "VLM_API_KEY": "legacy",
        }):
            config = self.config()
        self.assertEqual(config["base_url"], "https://legacy.invalid/v1")
        self.assertEqual(config["model"], "gpt-5.5")

    def test_a_lone_key_does_not_disable_the_catalog(self):
        with self._catalog(api_key_env="TEST_KEY"), patch.dict(os.environ, {
            "VLM_API_KEY": "forwarded-by-launcher",
        }):
            config = self.config()
        self.assertEqual(config["base_url"], "http://127.0.0.1:9999/v1")
        self.assertEqual(config["model"], "test-summarizer")

    def test_an_explicit_endpoint_does_not_require_a_valid_catalog(self):
        with patch.dict(os.environ, {
            "VLM_BASE_URL": "https://explicit.invalid/v1",
            "ROBONIX_LLM_CATALOG": "/nonexistent/catalog.yaml",
        }):
            config = self.config()
        self.assertEqual(config["base_url"], "https://explicit.invalid/v1")

    def test_keyless_catalog_is_usable(self):
        with self._catalog(id="local/keyless", model="local", features={}):
            config = self.config()
        self.assertFalse(config["requires_key"])
        self.assertEqual(config["api_key"], "")

    def test_catalog_load_error_is_not_hidden(self):
        os.environ["ROBONIX_LLM_CATALOG"] = "/nonexistent/catalog.yaml"
        with self.assertRaises(FileNotFoundError):
            self.config()

    def test_explicit_vlm_env_wins_over_catalog(self):
        with self._catalog(api_key_env="TEST_KEY"), patch.dict(os.environ, {
            "VLM_BASE_URL": "https://legacy.invalid/v1", "VLM_API_KEY": "legacy",
            "VLM_MODEL": "legacy-model",
        }):
            config = self.config()
        self.assertEqual(config, {
            "base_url": "https://legacy.invalid/v1", "api_key": "legacy",
            "model": "legacy-model", "protocol": "openai-chat",
            "requires_key": True,
        })


if __name__ == "__main__":
    unittest.main()

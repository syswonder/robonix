# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import asyncio
import logging
import os
from pathlib import Path
import socket
import sys
import tempfile
import threading
from types import SimpleNamespace
import unittest
from unittest import mock

import grpc
import uvicorn
from anyio.from_thread import start_blocking_portal

from robonix_api import capability
from robonix_api.atlas import _Atlas
from robonix_api.atlas_types import Capability, Kind, Transport
from robonix_api.capability import (
    Service,
    mcp_loopback_allowed_hosts,
    provider_bind_host,
)
from robonix_api.channel_mcp import _invoke, _session
from robonix_api.lifecycle import (
    CMD_SHUTDOWN,
    SHARED_DRIVER_CONTRACT_ID,
    build_lifecycle_servicer,
)


class ProviderBindHostTest(unittest.TestCase):
    def test_default_and_loopback_values_are_normalized(self) -> None:
        with mock.patch.dict(os.environ, {}, clear=True):
            self.assertEqual(provider_bind_host(), "0.0.0.0")
        self.assertEqual(provider_bind_host(" 127.0.0.1 "), "127.0.0.1")

    def test_hostname_ipv6_and_empty_values_are_rejected(self) -> None:
        for value in ("", "localhost", "::1", "not-an-address"):
            with self.subTest(value=value), self.assertRaises(ValueError):
                provider_bind_host(value)

    def test_loopback_bind_is_advertised_without_route_probe(self) -> None:
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(
            os.environ,
            {"ROBONIX_PROVIDER_BIND_HOST": "127.0.0.1"},
            clear=True,
        ):
            provider = Service(
                id="test_provider",
                namespace="robonix/service/test",
                pkg_root=Path(directory),
            )
            with mock.patch.object(provider, "resolve_host_ip") as resolve:
                self.assertEqual(provider._advertise_host(), "127.0.0.1")
                resolve.assert_not_called()

    def test_explicit_advertise_host_remains_authoritative(self) -> None:
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(
            os.environ,
            {
                "ROBONIX_PROVIDER_BIND_HOST": "127.0.0.1",
                "ROBONIX_ADVERTISE_HOST": "10.20.30.40",
            },
            clear=True,
        ):
            provider = Service(
                id="test_provider",
                namespace="robonix/service/test",
                pkg_root=Path(directory),
            )
            self.assertEqual(provider._advertise_host(), "10.20.30.40")

    def test_loopback_mcp_host_allowlist_covers_dynamic_port(self) -> None:
        self.assertEqual(
            mcp_loopback_allowed_hosts("127.0.0.1"),
            ["127.0.0.1", "127.0.0.1:*", "localhost", "localhost:*"],
        )
        self.assertEqual(mcp_loopback_allowed_hosts("0.0.0.0"), [])

    def test_all_provider_server_paths_use_one_bind_host(self) -> None:
        source = Path(__file__).parents[1] / "robonix_api" / "capability.py"
        text = source.read_text(encoding="utf-8")
        self.assertIn('FastMCP(\n            self.id,\n            host=self._bind_host,', text)
        self.assertIn("enable_dns_rebinding_protection=protect_loopback", text)
        self.assertIn("allowed_hosts=mcp_loopback_allowed_hosts(self._bind_host)", text)
        self.assertIn('add_insecure_port(f"{self._bind_host}:0")', text)
        self.assertIn('s.bind((self._bind_host, 0))', text)
        self.assertIn('host=self._bind_host,\n            port=self._mcp_port', text)


class _Ping:
    """Stand-in for a codegen input message an MCP tool takes."""

    @staticmethod
    def json_schema() -> dict:
        return {"type": "object", "properties": {}, "required": []}

    @staticmethod
    def from_dict(data: dict) -> "_Ping":
        return _Ping()


class _DriverResponse:
    """Stand-in for generated lifecycle_pb2.Driver_Response."""

    def __init__(self, *, ok: bool, state: str, error: str) -> None:
        self.ok = ok
        self.state = state
        self.error = error


def _generated_grpc() -> SimpleNamespace:
    """Stand-in for the generated contracts module bootstrap imports."""
    return SimpleNamespace(
        RobonixLifecycleDriverServicer=type(
            "RobonixLifecycleDriverServicer", (), {"Driver": lambda *_: None}
        ),
        add_RobonixLifecycleDriverServicer_to_server=lambda *_: None,
    )


def _mcp_provider(directory: str, name: str) -> Service:
    provider = Service(
        id=name,
        namespace=f"robonix/service/{name}",
        pkg_root=Path(directory),
    )

    @provider.mcp(f"robonix/service/{name}/ping")
    def ping(request: _Ping) -> str:
        """Reply to a ping."""
        return "pong"

    return provider


class McpServerLifecycleTest(unittest.TestCase):
    def test_concurrent_providers_take_distinct_ports_and_all_serve(self) -> None:
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(
            os.environ, {"ROBONIX_PROVIDER_BIND_HOST": "127.0.0.1"}, clear=True
        ):
            providers = [_mcp_provider(directory, f"p{i}") for i in range(8)]
            for provider in providers:
                self.addCleanup(provider._teardown)

            barrier = threading.Barrier(len(providers))
            failures: list[BaseException] = []

            def start(provider: Service) -> None:
                try:
                    barrier.wait(timeout=10)
                    provider._start_mcp_server()
                except BaseException as exc:  # noqa: BLE001
                    failures.append(exc)

            threads = [
                threading.Thread(target=start, args=(provider,))
                for provider in providers
            ]
            for thread in threads:
                thread.start()
            for thread in threads:
                thread.join(timeout=30)

            self.assertEqual(failures, [])
            ports = [provider._mcp_port for provider in providers]
            self.assertEqual(len(set(ports)), len(ports))
            for port in ports:
                with socket.create_connection(("127.0.0.1", port), timeout=2):
                    pass

    def test_declare_failure_fails_bootstrap_and_releases_both_ports(self) -> None:
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(
            os.environ,
            {
                "ROBONIX_PROVIDER_BIND_HOST": "127.0.0.1",
                "SCRIBE_LOG_DIR": directory,
            },
            clear=True,
        ):
            provider = _mcp_provider(directory, "decl")

            def declare(*, transport, **kwargs) -> str:
                if transport == Transport.MCP:
                    raise RuntimeError("Atlas rejected the MCP endpoint")
                return ""

            atlas = SimpleNamespace(
                register_service=lambda *args, **kwargs: None,
                start_heartbeat=lambda *args, **kwargs: None,
                query_contract=lambda *args, **kwargs: None,
                declare_capability=declare,
            )
            root = logging.getLogger()
            handlers, level = root.handlers[:], root.level

            def restore_logging() -> None:
                for handler in list(root.handlers):
                    root.removeHandler(handler)
                for handler in handlers:
                    root.addHandler(handler)
                root.setLevel(level)

            self.addCleanup(restore_logging)
            with mock.patch.object(capability, "ATLAS", atlas), mock.patch.object(
                capability, "_set_lifecycle_state", lambda *args, **kwargs: None
            ), mock.patch.dict(
                sys.modules,
                {
                    "robonix_contracts_pb2_grpc": _generated_grpc(),
                    "lifecycle_pb2": SimpleNamespace(Driver_Response=_DriverResponse),
                },
            ):
                with self.assertRaises(RuntimeError):
                    provider.bootstrap()

            self.assertIsNone(provider._mcp_server)
            self.assertIsNone(provider._mcp_server_thread)
            self.assertIsNone(provider._driver_server)
            for port in (provider._mcp_port, provider._driver_port):
                self.assertGreater(port, 0)
                with self.assertRaises(OSError):
                    socket.create_connection(("127.0.0.1", port), timeout=2)

    def test_teardown_stops_the_mcp_server_and_repeats_safely(self) -> None:
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(
            os.environ, {"ROBONIX_PROVIDER_BIND_HOST": "127.0.0.1"}, clear=True
        ):
            provider = _mcp_provider(directory, "stop")
            provider._start_mcp_server()
            thread = provider._mcp_server_thread
            port = provider._mcp_port

            provider._teardown()

            self.assertFalse(thread.is_alive())
            self.assertIsNone(provider._mcp_server)
            self.assertIsNone(provider._mcp_server_thread)
            with self.assertRaises(OSError):
                socket.create_connection(("127.0.0.1", port), timeout=2)

            provider._teardown()

    def test_teardown_cancels_a_pending_mcp_tool(self) -> None:
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(
            os.environ, {"ROBONIX_PROVIDER_BIND_HOST": "127.0.0.1"}, clear=True
        ):
            provider = _mcp_provider(directory, "drain")
            started = threading.Event()
            cancelled = threading.Event()

            @provider.mcp("robonix/service/drain/slow")
            async def slow(request: _Ping) -> None:
                started.set()
                try:
                    await asyncio.Event().wait()
                except asyncio.CancelledError:
                    cancelled.set()
                    raise

            provider._start_mcp_server()
            self.addCleanup(provider._teardown)
            thread = provider._mcp_server_thread
            with start_blocking_portal() as portal, portal.wrap_async_context_manager(
                _session(provider.mcp_endpoint, timeout=5)
            ) as session:
                call = portal.start_task_soon(_invoke, session, "slow", {}, 10)
                try:
                    self.assertTrue(started.wait(5))
                    provider._teardown()
                    self.assertTrue(cancelled.is_set())
                    self.assertFalse(thread.is_alive())
                finally:
                    call.cancel()

    def test_teardown_keeps_mcp_handles_until_the_thread_exits(self) -> None:
        with tempfile.TemporaryDirectory() as directory:
            provider = _mcp_provider(directory, "retry")
            server = provider._mcp_server = mock.Mock()
            thread = provider._mcp_server_thread = mock.Mock()
            sock = provider._mcp_socket = mock.Mock()
            thread.is_alive.side_effect = [True, False]

            provider._teardown()
            with self.assertRaisesRegex(RuntimeError, "still needs teardown"):
                provider._start_mcp_server()
            self.assertIs(provider._mcp_server, server)
            self.assertIs(provider._mcp_server_thread, thread)
            self.assertIs(provider._mcp_socket, sock)
            sock.close.assert_not_called()

            provider._teardown()
            self.assertEqual(thread.join.call_count, 2)
            sock.close.assert_called_once()
            self.assertIsNone(provider._mcp_server)
            self.assertIsNone(provider._mcp_server_thread)
            self.assertIsNone(provider._mcp_socket)

    def test_driver_shutdown_stops_the_mcp_server(self) -> None:
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(
            os.environ, {"ROBONIX_PROVIDER_BIND_HOST": "127.0.0.1"}, clear=True
        ):
            provider = _mcp_provider(directory, "shutdown")
            provider._start_mcp_server()
            thread = provider._mcp_server_thread
            port = provider._mcp_port

            built = build_lifecycle_servicer(
                provider.namespace,
                _generated_grpc(),
                _DriverResponse,
                on_shutdown_complete=provider._shutdown_after_driver_response,
                requested_contract_id=SHARED_DRIVER_CONTRACT_ID,
            )
            self.assertIsNotNone(built)
            response = built[0].Driver(
                SimpleNamespace(command=CMD_SHUTDOWN, config_json="{}"), None
            )

            self.assertEqual(response.state, "terminated")
            self.assertFalse(thread.is_alive())
            with self.assertRaises(OSError):
                socket.create_connection(("127.0.0.1", port), timeout=2)

    def test_mcp_startup_failure_raises_and_releases_the_port(self) -> None:
        with tempfile.TemporaryDirectory() as directory, mock.patch.dict(
            os.environ, {"ROBONIX_PROVIDER_BIND_HOST": "127.0.0.1"}, clear=True
        ):
            provider = _mcp_provider(directory, "fail")

            with mock.patch.object(
                uvicorn.Server, "run", lambda self, sockets=None: None
            ):
                with self.assertRaises(RuntimeError):
                    provider._start_mcp_server()

            self.assertIsNone(provider._mcp_server)
            self.assertIsNone(provider._mcp_server_thread)
            self.assertGreater(provider._mcp_port, 0)
            with socket.socket() as probe:
                probe.bind(("127.0.0.1", provider._mcp_port))

    def test_atlas_declare_propagates_already_exists_on_endpoint_collision(self) -> None:
        class _AlreadyExistsError(grpc.RpcError):
            def code(self):
                return grpc.StatusCode.ALREADY_EXISTS

            def details(self) -> str:
                return "endpoint 'http://127.0.0.1:44232/mcp' already registered on transport 'Mcp'"

        atlas = _Atlas()
        atlas._pb = SimpleNamespace(
            DeclareCapabilityRequest=lambda **kwargs: SimpleNamespace(**kwargs),
            TransportParams=lambda **kwargs: SimpleNamespace(**kwargs),
            McpParams=lambda **kwargs: SimpleNamespace(**kwargs),
            TRANSPORT_GRPC=int(Transport.GRPC),
            TRANSPORT_ROS2=int(Transport.ROS2),
            TRANSPORT_MCP=int(Transport.MCP),
            TRANSPORT_UNSPECIFIED=int(Transport.UNSPECIFIED),
        )
        atlas._stub = SimpleNamespace(
            DeclareCapability=mock.Mock(side_effect=_AlreadyExistsError()),
        )

        with mock.patch.object(atlas, "find_capability", return_value=[]):
            with self.assertRaises(_AlreadyExistsError):
                atlas.declare_capability(
                    "svc_b",
                    "robonix/service/demo/ping",
                    Transport.MCP,
                    "http://127.0.0.1:44232/mcp",
                )

        other_owner = [
            Capability(
                provider_id="svc_a",
                provider_kind=Kind.SERVICE,
                contract_id="robonix/service/demo/ping",
                transport=Transport.MCP,
            )
        ]
        with mock.patch.object(atlas, "find_capability", return_value=other_owner):
            with self.assertRaises(_AlreadyExistsError):
                atlas.declare_capability(
                    "svc_b",
                    "robonix/service/demo/ping",
                    Transport.MCP,
                    "http://127.0.0.1:44232/mcp",
                )

        same_owner = [
            Capability(
                provider_id="svc_b",
                provider_kind=Kind.SERVICE,
                contract_id="robonix/service/demo/ping",
                transport=Transport.MCP,
            )
        ]
        with mock.patch.object(atlas, "find_capability", return_value=same_owner):
            self.assertEqual(
                atlas.declare_capability(
                    "svc_b",
                    "robonix/service/demo/ping",
                    Transport.MCP,
                    "http://127.0.0.1:44232/mcp",
                ),
                "http://127.0.0.1:44232/mcp",
            )


if __name__ == "__main__":
    unittest.main()

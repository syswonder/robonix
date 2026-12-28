"""Shared fixtures: a robonix_api stand-in and loopback HTTP fake servers.

Nothing here reaches the internet, and no real API key is used.
"""
from __future__ import annotations

import ipaddress
import json
import socket
import sys
import threading
import time
from http.server import BaseHTTPRequestHandler, ThreadingHTTPServer

import pytest

import support  # noqa: E402

sys.modules["robonix_api"] = support.robonix_api_stub()


# -- no internet --------------------------------------------------------------
# Every test runs with off-host connections and real DNS lookups refused, so
# a test that would leave the machine fails instead of reaching a server.

_real_connect = socket.socket.connect
_real_getaddrinfo = socket.getaddrinfo
LOCAL_NAMES = {"localhost", "127.0.0.1", "::1"}


def _guarded_connect(sock, address):
    host = address[0] if isinstance(address, tuple) else ""
    if sock.family in (socket.AF_INET, socket.AF_INET6) and not ipaddress.ip_address(host).is_loopback:
        raise ConnectionRefusedError(f"test tried to reach {host}")
    return _real_connect(sock, address)


def _guarded_getaddrinfo(host, *args, **kwargs):
    if host not in LOCAL_NAMES:
        raise socket.gaierror(f"test tried to resolve {host}")
    return _real_getaddrinfo(host, *args, **kwargs)


@pytest.fixture(autouse=True)
def no_internet(monkeypatch):
    monkeypatch.setattr(socket.socket, "connect", _guarded_connect)
    monkeypatch.setattr(socket, "getaddrinfo", _guarded_getaddrinfo)


# -- loopback HTTP fake -----------------------------------------------------

class FakeServer:
    """One loopback HTTP server. Set .status/.body/.headers/.delay_s per test."""

    def __init__(self) -> None:
        self.hits: list[dict] = []
        self.status = 200
        self.body: bytes = json.dumps({"results": []}).encode()
        self.headers: dict = {"Content-Type": "application/json"}
        self.delay_s = 0.0
        server = self

        class Handler(BaseHTTPRequestHandler):
            def _serve(self) -> None:
                length = int(self.headers.get("Content-Length") or 0)
                server.hits.append({
                    "method": self.command,
                    "path": self.path,
                    "headers": dict(self.headers),
                    "body": self.rfile.read(length) if length else b"",
                })
                if server.delay_s:
                    time.sleep(server.delay_s)
                self.send_response(server.status)
                for k, v in server.headers.items():
                    self.send_header(k, v)
                self.send_header("Content-Length", str(len(server.body)))
                self.end_headers()
                self.wfile.write(server.body)

            do_POST = do_GET = _serve

            def log_message(self, *args) -> None:
                return

        self._httpd = ThreadingHTTPServer(("127.0.0.1", 0), Handler)
        self._httpd.daemon_threads = True
        self.url = f"http://127.0.0.1:{self._httpd.server_address[1]}/v1/tools/search"
        threading.Thread(target=self._httpd.serve_forever, args=(0.05,), daemon=True).start()

    def reply_json(self, payload, status: int = 200) -> None:
        self.status = status
        self.body = json.dumps(payload).encode()

    def close(self) -> None:
        self._httpd.shutdown()
        self._httpd.server_close()


@pytest.fixture
def make_server():
    servers: list[FakeServer] = []

    def factory() -> FakeServer:
        s = FakeServer()
        servers.append(s)
        return s

    yield factory
    for s in servers:
        s.close()


@pytest.fixture
def server(make_server) -> FakeServer:
    return make_server()

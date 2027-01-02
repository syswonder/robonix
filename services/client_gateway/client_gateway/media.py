from __future__ import annotations

import asyncio
import base64
import contextlib
import hashlib
import logging
import secrets
import socket
import tempfile
from pathlib import Path

import httpx
import psutil

log = logging.getLogger(__name__)
PUBLISHER_INITIAL_BACKOFF_S = 1
PUBLISHER_MAX_BACKOFF_S = 10
PUBLISHER_STATUS_INTERVAL_S = 0.5
PUBLISHER_READY_TIMEOUT_S = 30


class MediaSupervisor:
    """Own MediaMTX and FFmpeg publishers for deployment-declared RTSP links."""

    def __init__(self, config, links):
        self.config = config
        self.links = [link for link in links if link.kind == "video" and not link.webrtc_url]
        self.process: asyncio.subprocess.Process | None = None
        self.publishers: dict[str, asyncio.subprocess.Process] = {}
        self.ready_publishers: set[str] = set()
        self.server_ready = False
        self._api_address = f"127.0.0.1:{config.media_api_port}"
        self._api_password = ""
        self.config_path: Path | None = None
        self.errors: dict[str, str] = {}
        self.server_log: list[str] = []
        self.log_task: asyncio.Task | None = None
        self.publisher_logs: dict[str, list[str]] = {}
        self.publisher_tasks: list[asyncio.Task] = []
        self.advertised_host = ""
        for link in self.links:
            self.webrtc_url(link)

    def _resolve_host(self) -> None:
        if self.config.media_advertise_hosts:
            host = self.config.media_advertise_hosts[0]
        else:
            probe = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
            try:
                probe.connect(("8.8.8.8", 80))
                host = probe.getsockname()[0]
            except OSError:
                host = "127.0.0.1"
            finally:
                probe.close()
        self.advertised_host = host

    @property
    def enabled(self) -> bool:
        return bool(self.links) and self.config.media_enabled

    def webrtc_url(self, link) -> str | None:
        if link.webrtc_url:
            return link.webrtc_url
        if not self.config.media_enabled:
            return None
        self._resolve_host()
        return f"{self.config.media_signaling_base.rstrip('/')}/{self.stream_path(link)}/whep"

    async def start(self):
        if not self.enabled:
            return
        self.errors.pop("mediamtx", None)
        try:
            await self._start_server()
        except (OSError, RuntimeError, asyncio.TimeoutError, psutil.Error) as exc:
            log.warning("MediaMTX failed to start: %s", exc)
            self.errors["mediamtx"] = "MediaMTX failed to start"
            await self.close()
            return
        self.server_ready = True
        self.publisher_tasks = [
            asyncio.create_task(self._supervise_publisher(link)) for link in self.links
        ]

    async def _start_server(self):
        hosts = sorted(set(self.config.media_advertise_hosts or ([self.advertised_host] if self.advertised_host else [])))
        if not hosts:
            self._resolve_host()
            hosts = [self.advertised_host]
        # Studio can proxy loopback services, so localhost alone cannot authorize API calls.
        self._api_password = secrets.token_urlsafe(32)
        digest = hashlib.sha256(self._api_password.encode()).digest()
        config_text = "\n".join([
            "authInternalUsers:",
            "  - user: any",
            "    permissions:",
            "      - action: publish",
            "      - action: read",
            "      - action: playback",
            "  - user: gateway",
            f"    pass: 'sha256:{base64.b64encode(digest).decode()}'",
            "    ips: ['127.0.0.1']",
            "    permissions:",
            "      - action: api",
            f"rtspAddress: '{self.config.media_bind_host}:{self.config.media_rtsp_port}'",
            f"rtpAddress: '127.0.0.1:{self.config.media_rtp_port}'",
            f"rtcpAddress: '127.0.0.1:{self.config.media_rtcp_port}'",
            f"rtmpAddress: '127.0.0.1:{self.config.media_rtmp_port}'",
            f"hlsAddress: '127.0.0.1:{self.config.media_hls_port}'",
            f"srtAddress: '127.0.0.1:{self.config.media_srt_port}'",
            "moq: false",
            "api: yes",
            f"apiAddress: '{self._api_address}'",
            "webrtc: yes",
            f"webrtcAddress: '127.0.0.1:{self.config.media_signaling_port}'",
            f"webrtcLocalUDPAddress: ':{self.config.media_udp_port_min}'",
            "webrtcIPsFromInterfaces: false",
            f"webrtcAdditionalHosts: [{', '.join(repr(host) for host in hosts)}]",
            "paths:",
            *[
                line
                for link in self.links
                for line in (
                    f"  {self.stream_path(link)}:",
                    "    source: publisher",
                    "    overridePublisher: yes",
                )
            ],
            "",
        ])
        with tempfile.NamedTemporaryFile("w", prefix="robonix-mediamtx-", suffix=".yml", delete=False) as stream:
            stream.write(config_text)
            self.config_path = Path(stream.name)
        self.process = await asyncio.create_subprocess_exec(
            self.config.mediamtx_binary, str(self.config_path),
            stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
        )
        self.log_task = asyncio.create_task(self._collect_server_log())
        await asyncio.wait_for(self._wait_api(), 4)

    def _api_client(self) -> httpx.AsyncClient:
        return httpx.AsyncClient(
            base_url=f"http://{self._api_address}", auth=("gateway", self._api_password),
            trust_env=False, timeout=0.5,
        )

    def _owns_api_listener(self, pid: int) -> bool:
        return any(
            conn.status == psutil.CONN_LISTEN
            and f"{conn.laddr.ip}:{conn.laddr.port}" == self._api_address
            for conn in psutil.Process(pid).net_connections(kind="tcp4")
        )

    async def _wait_api(self):
        async with self._api_client() as client:
            while self.process.returncode is None:
                # Basic auth is sent on the first request, even if another process owns the port.
                if not await asyncio.to_thread(self._owns_api_listener, self.process.pid):
                    await asyncio.sleep(0.1)
                    continue
                if self.process.returncode is not None:
                    break
                try:
                    response = await client.get("/v3/config/global/get")
                    if response.is_success and self.process.returncode is None:
                        return
                except httpx.HTTPError:
                    pass
                await asyncio.sleep(0.1)
        await self.log_task
        detail = "\n".join(self.server_log)[-1000:]
        raise RuntimeError(f"MediaMTX exited during startup: {detail}")

    async def _collect_server_log(self):
        if not self.process or not self.process.stdout:
            return
        while line := await self.process.stdout.readline():
            self.server_log.append(line.decode(errors="replace").rstrip())
            del self.server_log[:-100]

    async def _start_publisher(self, link):
        path = f"rtsp://127.0.0.1:{self.config.media_rtsp_port}/{self.stream_path(link)}"
        return await asyncio.create_subprocess_exec(
            self.config.ffmpeg_binary, "-nostdin", "-hide_banner", "-loglevel", "warning",
            "-rtsp_transport", "tcp", "-i", link.upstream_url,
            "-an", "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency",
            "-f", "rtsp", "-rtsp_transport", "tcp", path,
            stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.PIPE,
        )

    async def _supervise_publisher(self, link):
        key = f"{link.owner_id}/{link.name}"
        delay = PUBLISHER_INITIAL_BACKOFF_S
        loop = asyncio.get_running_loop()
        async with self._api_client() as client:
            while self._server_running():
                try:
                    process = await self._start_publisher(link)
                except OSError:
                    self.errors[key] = "FFmpeg failed to start"
                else:
                    self.publishers[key] = process
                    self.publisher_logs[key] = []
                    reader = asyncio.create_task(self._collect_publisher_log(key, process))
                    ready_deadline = loop.time() + PUBLISHER_READY_TIMEOUT_S
                    try:
                        while self._server_running() and process.returncode is None:
                            if await self._path_ready(client, link):
                                self.ready_publishers.add(key)
                                self.errors.pop(key, None)
                                delay = PUBLISHER_INITIAL_BACKOFF_S
                                ready_deadline = loop.time() + PUBLISHER_READY_TIMEOUT_S
                            else:
                                self.ready_publishers.discard(key)
                                if loop.time() >= ready_deadline:
                                    self.errors[key] = "FFmpeg did not publish a ready stream"
                                    break
                            await asyncio.sleep(PUBLISHER_STATUS_INTERVAL_S)
                        else:
                            if self._server_running():
                                self.errors[key] = "FFmpeg exited"
                    finally:
                        self.ready_publishers.discard(key)
                        try:
                            await self._stop_process(process)
                        finally:
                            reader.cancel()
                            await asyncio.gather(reader, return_exceptions=True)
                            if process.returncode is not None:
                                self.publishers.pop(key, None)
                if self._server_running():
                    await asyncio.sleep(delay)
                    delay = min(delay * 2, PUBLISHER_MAX_BACKOFF_S)

    async def _path_ready(self, client: httpx.AsyncClient, link) -> bool:
        try:
            response = await client.get(f"/v3/paths/get/{self.stream_path(link)}")
            data = response.json() if response.is_success else None
            return isinstance(data, dict) and data.get("available", data.get("ready")) is True
        except (httpx.HTTPError, ValueError):
            return False

    async def _collect_publisher_log(self, key, process):
        while True:
            chunk = await process.stderr.read(4096)
            if not chunk:
                break
            self.publisher_logs[key].append(chunk.decode(errors="replace").rstrip())
            del self.publisher_logs[key][:-20]

    @staticmethod
    def stream_path(link) -> str:
        key = f"{link.owner_id}\0{link.name}".encode()
        return f"rbnx_{hashlib.sha256(key).hexdigest()}"

    def _server_running(self) -> bool:
        return self.server_ready and self.process is not None and self.process.returncode is None

    def _publisher_ready(self, key: str) -> bool:
        publisher = self.publishers.get(key)
        return (
            self._server_running() and key in self.ready_publishers
            and publisher is not None and publisher.returncode is None
        )

    def available(self, link) -> bool:
        return bool(link.webrtc_url) or self._publisher_ready(f"{link.owner_id}/{link.name}")

    def status(self) -> dict:
        keys = (f"{link.owner_id}/{link.name}" for link in self.links) if self.enabled else ()
        return {
            "state": "disabled" if not self.enabled else (
                "ready" if self._server_running() else "unavailable"
            ),
            "publishers": {
                key: "ready" if self._publisher_ready(key) else "unavailable" for key in keys
            },
            "errors": dict(self.errors),
            "server_log": self.server_log[-20:],
        }

    @staticmethod
    async def _stop_process(process):
        if process.returncode is not None:
            return
        with contextlib.suppress(ProcessLookupError):
            process.terminate()
        try:
            await asyncio.wait_for(process.wait(), 3)
        except asyncio.TimeoutError:
            with contextlib.suppress(ProcessLookupError):
                process.kill()
            await process.wait()

    async def close(self):
        self.server_ready = False
        for task in self.publisher_tasks:
            task.cancel()
        await asyncio.gather(*self.publisher_tasks, return_exceptions=True)
        self.publisher_tasks.clear()
        await asyncio.gather(*(self._stop_process(process) for process in self.publishers.values()))
        self.publishers.clear()
        self.ready_publishers.clear()
        if self.process:
            await self._stop_process(self.process)
            self.process = None
        self._api_password = ""
        if self.log_task:
            self.log_task.cancel()
            await asyncio.gather(self.log_task, return_exceptions=True)
            self.log_task = None
        if self.config_path:
            self.config_path.unlink(missing_ok=True)
            self.config_path = None

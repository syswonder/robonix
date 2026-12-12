from __future__ import annotations

import asyncio
import contextlib
import hashlib
import logging
import socket
import tempfile
from pathlib import Path

import httpx

log = logging.getLogger(__name__)


class MediaSupervisor:
    """Own MediaMTX and FFmpeg publishers for deployment-declared RTSP links."""

    def __init__(self, config, links):
        self.config = config
        self.links = [link for link in links if link.kind == "video" and not link.webrtc_url]
        self.process: asyncio.subprocess.Process | None = None
        self.publishers: dict[str, asyncio.subprocess.Process] = {}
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
        hosts = sorted(set(self.config.media_advertise_hosts or ([self.advertised_host] if self.advertised_host else [])))
        if not hosts:
            self._resolve_host()
            hosts = [self.advertised_host]
        config_text = "\n".join([
            f"rtspAddress: '{self.config.media_bind_host}:{self.config.media_rtsp_port}'",
            f"rtpAddress: '127.0.0.1:{self.config.media_rtp_port}'",
            f"rtcpAddress: '127.0.0.1:{self.config.media_rtcp_port}'",
            f"rtmpAddress: '127.0.0.1:{self.config.media_rtmp_port}'",
            f"hlsAddress: '127.0.0.1:{self.config.media_hls_port}'",
            f"srtAddress: '127.0.0.1:{self.config.media_srt_port}'",
            "moq: false",
            "api: yes",
            f"apiAddress: '127.0.0.1:{self.config.media_api_port}'",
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
        try:
            self.process = await asyncio.create_subprocess_exec(
                self.config.mediamtx_binary, str(self.config_path),
                stdout=asyncio.subprocess.PIPE, stderr=asyncio.subprocess.STDOUT,
            )
            self.log_task = asyncio.create_task(self._collect_server_log())
            await self._wait_api()
            for link in self.links:
                await self._start_publisher(link)
        except Exception:
            await self.close()
            raise

    async def _wait_api(self):
        async with httpx.AsyncClient(trust_env=False, timeout=0.5) as client:
            for _ in range(40):
                if self.process and self.process.returncode is not None:
                    detail = "\n".join(self.server_log)[-1000:]
                    raise RuntimeError(f"MediaMTX exited during startup: {detail}")
                try:
                    response = await client.get(
                        f"http://127.0.0.1:{self.config.media_api_port}/v3/config/global/get"
                    )
                    if response.status_code < 500:
                        return
                except httpx.HTTPError:
                    pass
                await asyncio.sleep(0.1)
        raise TimeoutError("MediaMTX did not become ready")

    async def _collect_server_log(self):
        if not self.process or not self.process.stdout:
            return
        while line := await self.process.stdout.readline():
            self.server_log.append(line.decode(errors="replace").rstrip())
            del self.server_log[:-100]

    async def _start_publisher(self, link):
        host = self.stream_path(link)
        path = f"rtsp://127.0.0.1:{self.config.media_rtsp_port}/{host}"
        process = await asyncio.create_subprocess_exec(
            self.config.ffmpeg_binary, "-nostdin", "-hide_banner", "-loglevel", "warning",
            "-rtsp_transport", "tcp", "-i", link.upstream_url,
            "-an", "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency",
            "-f", "rtsp", "-rtsp_transport", "tcp", path,
            stdout=asyncio.subprocess.DEVNULL, stderr=asyncio.subprocess.PIPE,
        )
        key = f"{link.owner_id}/{link.name}"
        self.publishers[key] = process
        self.publisher_logs[key] = []
        self.publisher_tasks.append(asyncio.create_task(self._collect_publisher_log(key, process)))
        await asyncio.sleep(0.1)
        if process.returncode is not None:
            self.errors[key] = "FFmpeg exited during startup"

    async def _collect_publisher_log(self, key, process):
        while True:
            chunk = await process.stderr.read(4096)
            if not chunk:
                break
            self.publisher_logs[key].append(chunk.decode(errors="replace").rstrip())
            del self.publisher_logs[key][:-20]
        if process.returncode not in {None, 0}:
            self.errors[key] = "FFmpeg exited"

    @staticmethod
    def stream_path(link) -> str:
        key = f"{link.owner_id}\0{link.name}".encode()
        return f"rbnx_{hashlib.sha256(key).hexdigest()}"

    def status(self) -> dict:
        return {
            "state": "disabled" if not self.enabled else (
                "ready" if self.process and self.process.returncode is None and not self.errors else "unavailable"
            ),
            "publishers": {
                key: "ready" if process.returncode is None and key not in self.errors else "unavailable"
                for key, process in self.publishers.items()
            },
            "errors": dict(self.errors),
            "server_log": self.server_log[-20:],
        }

    async def close(self):
        processes = [*self.publishers.values()]
        self.publishers.clear()
        if self.process:
            processes.append(self.process)
            self.process = None
        for process in processes:
            if process.returncode is None:
                process.terminate()
        for process in processes:
            if process.returncode is None:
                with contextlib.suppress(asyncio.TimeoutError):
                    await asyncio.wait_for(process.wait(), 3)
            if process.returncode is None:
                process.kill()
                await process.wait()
        for task in self.publisher_tasks:
            task.cancel()
        await asyncio.gather(*self.publisher_tasks, return_exceptions=True)
        self.publisher_tasks.clear()
        if self.log_task:
            self.log_task.cancel()
            await asyncio.gather(self.log_task, return_exceptions=True)
            self.log_task = None
        if self.config_path:
            self.config_path.unlink(missing_ok=True)
            self.config_path = None

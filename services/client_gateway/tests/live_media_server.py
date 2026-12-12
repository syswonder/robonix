"""Isolated RTSP source plus the real Gateway media supervisor for browser E2E."""
from __future__ import annotations

import asyncio
import os
import signal
import subprocess
import tempfile
from pathlib import Path

import uvicorn

from client_gateway.app import create_app
from client_gateway.capabilities import Capabilities
from client_gateway.config import GatewayConfig


async def main():
    mediamtx = os.environ["ROBONIX_MEDIAMTX_BIN"]
    media_host = os.environ.get("ROBONIX_LIVE_MEDIA_HOST", "127.0.0.1")
    work = Path(tempfile.mkdtemp(prefix="robonix-media-e2e-"))
    source_config = work / "source.yml"
    source_config.write_text("\n".join([
        "rtspAddress: '127.0.0.1:18554'", "rtpAddress: '127.0.0.1:18556'",
        "rtcpAddress: '127.0.0.1:18557'", "rtmp: false", "hls: false",
        "webrtc: false", "srt: false", "moq: false", "api: false",
        "metrics: false", "pprof: false", "paths:", "  all_others:",
        "    source: publisher", "    overridePublisher: true", "",
    ]))
    source = await asyncio.create_subprocess_exec(
        mediamtx, str(source_config), stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    await asyncio.sleep(0.4)
    publisher = await asyncio.create_subprocess_exec(
        "ffmpeg", "-nostdin", "-hide_banner", "-loglevel", "error", "-re",
        "-f", "lavfi", "-i", "testsrc2=size=320x240:rate=10", "-an",
        "-c:v", "libx264", "-preset", "ultrafast", "-tune", "zerolatency",
        "-f", "rtsp", "-rtsp_transport", "tcp", "rtsp://127.0.0.1:18554/front",
        stdout=subprocess.DEVNULL, stderr=subprocess.DEVNULL,
    )
    config = GatewayConfig(
        host="127.0.0.1", port=18787, media_enabled=True,
        mediamtx_binary=mediamtx,
        media_signaling_base="http://127.0.0.1:18889",
        media_rtsp_port=18555, media_signaling_port=18889, media_api_port=18997,
        media_rtp_port=18600, media_rtcp_port=18601,
        media_rtmp_port=18602, media_hls_port=18603, media_srt_port=18604,
        media_advertise_hosts=[media_host], media_udp_port_min=18189,
        discovery_interval_s=0.2,
        fixed_links=[{
            "owner_id": "camera", "name": "front", "title": "RTSP test source",
            "kind": "video", "upstream_url": "rtsp://127.0.0.1:18554/front",
        }],
    )
    capabilities = Capabilities(None, "media-e2e", config)
    app = create_app(config, capabilities)
    server = uvicorn.Server(uvicorn.Config(app, host=config.host, port=config.port,
                                           log_level="warning", access_log=False))
    try:
        await server.serve()
    finally:
        if publisher.returncode is None:
            publisher.terminate()
        if source.returncode is None:
            source.terminate()
        await asyncio.gather(publisher.wait(), source.wait())
        for path in work.iterdir():
            path.unlink(missing_ok=True)
        work.rmdir()


if __name__ == "__main__":
    asyncio.run(main())

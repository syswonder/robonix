import asyncio
from types import SimpleNamespace

from client_gateway.config import GatewayConfig
from client_gateway.media import MediaSupervisor


def test_ffmpeg_stderr_is_drained_without_unbounded_or_public_diagnostics():
    async def run():
        reader = asyncio.StreamReader()
        reader.feed_data(b"private upstream diagnostic " * 100000)
        reader.feed_eof()
        media = MediaSupervisor(GatewayConfig(), [])
        media.publisher_logs["test"] = []
        await media._collect_publisher_log("test", SimpleNamespace(stderr=reader, returncode=1))
        assert len(media.publisher_logs["test"]) <= 20
        assert sum(len(chunk) for chunk in media.publisher_logs["test"]) <= 20 * 4096
        assert reader.at_eof()
        assert media.status()["errors"] == {"test": "FFmpeg exited"}
        assert "private upstream" not in str(media.status())
    asyncio.run(run())

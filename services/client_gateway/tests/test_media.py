import asyncio
from types import SimpleNamespace

from client_gateway.config import GatewayConfig
from client_gateway.media import MediaSupervisor


def test_managed_video_paths_distinguish_link_keys():
    links = [
        {"owner_id": owner, "name": name, "title": "Camera", "kind": "video",
         "upstream_url": "rtsp://camera/front"}
        for owner, name in (("a-b", "cam"), ("a_b", "cam"), ("a", "b_cam"), ("a_b", "cam2"))
    ]
    config = GatewayConfig(media_enabled=True, fixed_links=links)
    media = MediaSupervisor(config, config.fixed_links)
    paths = [media.stream_path(link) for link in config.fixed_links]
    assert len(set(paths)) == len(paths)
    assert paths == [media.stream_path(link) for link in config.fixed_links]
    assert [media.webrtc_url(link).rsplit("/", 2)[-2] for link in config.fixed_links] == paths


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

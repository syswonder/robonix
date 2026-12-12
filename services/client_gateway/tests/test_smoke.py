import asyncio
from pathlib import Path
import runpy
from unittest.mock import patch


def test_stream_check_continues_after_event_and_frame_timeouts():
    smoke = runpy.run_path(str(Path(__file__).resolve().parents[1] / "scripts" / "smoke.py"))
    check_streams = smoke["check_streams"]
    report = smoke["Report"]()
    catalog = {"streams": [
        {"provider_id": "test", "contract_id": f"test/{name}", "status": "ready",
         "stream_mode": "rpc_server_stream", "stream_path": f"/{name}"}
        for name in ("events", "frames", "active")
    ]}

    async def open_stream(url, request):
        if not url.endswith("/active"):
            raise asyncio.TimeoutError
        return "{}"

    with patch.dict(check_streams.__globals__, open_stream=open_stream):
        check_streams(catalog, "http://gateway", report)

    assert [(row["name"], row["status"]) for row in report.rows] == [
        ("test events", "SKIP"), ("test frames", "FAIL"), ("test active", "PASS"),
    ]

#!/usr/bin/env python3
"""L2 deployment smoke: a ready directory entry must answer once.

Defaults are deliberately non-destructive: read-only queries and snapshots
only. Actions, navigation and write RPCs require ``--allow-writes``; inputs
require ``--allow-publish``. Streams are opened for at most three seconds.

Usage:
    smoke.py --gateway http://127.0.0.1:7870
    smoke.py --gateway http://127.0.0.1:7870 --json
"""

from __future__ import annotations

import argparse
import asyncio
import json
import sys
import urllib.error
import urllib.request
from typing import Any

NO_PROXY = urllib.request.build_opener(urllib.request.ProxyHandler({}))
JPEG = b"\xff\xd8"
STREAM_TIMEOUT = 3.0
# These request fields are optional by contract (empty id = active/default).
OPTIONAL_FIELDS = {"robot_id", "include_assets"}
EVENT_STREAMS = {"events", "wake_word", "dialog", "voice", "submit"}


def required_fields(entry: dict[str, Any]) -> list[str]:
    return [field["name"] for field in (entry.get("request_fields") or [])
            if field["name"] not in OPTIONAL_FIELDS]


def get(url: str, timeout: float) -> tuple[int, bytes, dict[str, str]]:
    try:
        with NO_PROXY.open(urllib.request.Request(url), timeout=timeout) as response:
            return response.status, response.read(), dict(response.headers)
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read(), dict(exc.headers)


def post(url: str, payload: dict[str, Any], timeout: float) -> tuple[int, bytes]:
    request = urllib.request.Request(
        url, data=json.dumps(payload).encode(), method="POST",
        headers={"Content-Type": "application/json"},
    )
    try:
        with NO_PROXY.open(request, timeout=timeout) as response:
            return response.status, response.read()
    except urllib.error.HTTPError as exc:
        return exc.code, exc.read()


def first_line(exc: BaseException) -> str:
    lines = str(exc).strip().splitlines()
    return lines[0] if lines else type(exc).__name__


def jpeg_ok(body: bytes) -> bool:
    return len(body) > 2 and body[:2] == JPEG


class Report:
    def __init__(self) -> None:
        self.rows: list[dict[str, str]] = []

    def add(self, section: str, name: str, status: str, detail: str = "") -> None:
        self.rows.append({"section": section, "name": name, "status": status,
                          "detail": detail})

    def counts(self) -> dict[str, int]:
        return {status: sum(row["status"] == status for row in self.rows)
                for status in ("PASS", "FAIL", "SKIP")}


def check_sources(catalog: dict[str, Any], base: str, timeout: float, report: Report) -> None:
    for source in catalog.get("sources", []):
        name = f"{source['provider_id']} {source['contract_id'].rsplit('/', 1)[-1]}"
        if source.get("status") != "ready":
            report.add("source", name, "SKIP", f"status={source.get('status')}")
            continue
        kind = source.get("kind")
        path = source.get("snapshot_path")
        if not path:
            report.add("source", name, "FAIL", "no snapshot_path")
            continue
        status, body, headers = get(base + path, timeout)
        if status != 200 or not body:
            report.add("source", name, "FAIL", f"snapshot HTTP {status}, {len(body)} bytes")
            continue
        if kind == "rgb" and not jpeg_ok(body):
            report.add("source", name, "FAIL", "snapshot is not JPEG")
            continue
        if kind == "depth":
            if not jpeg_ok(body):
                report.add("source", name, "FAIL", "depth preview is not JPEG")
                continue
            binary = source.get("binary_path")
            if binary:
                bstatus, bbody, _ = get(base + binary, timeout)
                if bstatus != 200 or not bbody:
                    report.add("source", name, "FAIL",
                               f"depth binary HTTP {bstatus}, {len(bbody)} bytes")
                    continue
        if kind in {"pointcloud", "scan2d", "occupancy_grid"}:
            binary = source.get("binary_path")
            layout = source.get("binary_layout") or {}
            if not binary:
                report.add("source", name, "FAIL", "no binary_path")
                continue
            bstatus, bbody, _ = get(base + binary, timeout)
            if bstatus != 200 or not bbody:
                report.add("source", name, "FAIL",
                           f"binary HTTP {bstatus}, {len(bbody)} bytes")
                continue
            expected = None
            if kind == "scan2d":
                expected = (int(layout.get("ranges_count", 0))
                            + int(layout.get("intensities_count", 0))) * 4
            elif kind == "occupancy_grid":
                expected = int(layout.get("width", 0)) * int(layout.get("height", 0))
            elif kind == "pointcloud":
                expected = (int(layout.get("width", 0)) * int(layout.get("height", 0))
                            * int(layout.get("point_step", 0)))
            if expected and len(bbody) < expected:
                report.add("source", name, "FAIL",
                           f"binary {len(bbody)} < layout {expected}")
                continue
        report.add("source", name, "PASS", f"{len(body)} bytes")


def check_queries(catalog: dict[str, Any], base: str, timeout: float, report: Report) -> None:
    for query in catalog.get("queries", []):
        name = f"{query['provider_id']} {query['contract_id'].rsplit('/', 1)[-1]}"
        if query.get("status") != "ready":
            report.add("query", name, "SKIP", f"status={query.get('status')}")
            continue
        fields = required_fields(query)
        snapshot = query.get("snapshot_path")
        if snapshot and query["contract_id"].rsplit("/", 1)[-1].endswith("snapshot"):
            status, body, _ = get(base + snapshot, timeout)
            if status != 200 or not body:
                report.add("query", name, "FAIL",
                           f"snapshot HTTP {status}, {len(body)} bytes")
                continue
            if "camera" in query["contract_id"] and not jpeg_ok(body):
                report.add("query", name, "FAIL", "camera snapshot is not JPEG")
                continue
            report.add("query", name, "PASS", f"{len(body)} bytes")
            continue
        if fields:
            report.add("query", name, "SKIP",
                       "requires fields: " + ",".join(fields))
            continue
        invoke = query.get("invoke_path")
        if not invoke:
            report.add("query", name, "FAIL", "no invoke_path")
            continue
        status, body = post(base + invoke, {}, timeout)
        if status != 200:
            detail = body[:160].decode("utf-8", "replace")
            report.add("query", name, "FAIL", f"HTTP {status}: {detail}")
            continue
        try:
            decoded = json.loads(body)
        except ValueError:
            report.add("query", name, "FAIL", "response is not JSON")
            continue
        if not isinstance(decoded, dict):
            report.add("query", name, "FAIL", "response is not an object")
            continue
        report.add("query", name, "PASS", f"{len(body)} bytes, {len(decoded)} keys")


def check_read_rpcs(catalog: dict[str, Any], base: str, timeout: float,
                    report: Report, allow_writes: bool) -> None:
    for rpc in catalog.get("rpcs", []):
        name = f"{rpc['provider_id']} {rpc['contract_id'].rsplit('/', 1)[-1]}"
        if rpc.get("status") != "ready":
            report.add("rpc", name, "SKIP", f"status={rpc.get('status')}")
            continue
        read_only = bool(rpc.get("read_only"))
        fields = required_fields(rpc)
        leaf = rpc["contract_id"].rsplit("/", 1)[-1]
        if not read_only and not allow_writes:
            report.add("rpc", name, "SKIP", "write RPC (use --allow-writes)")
            continue
        if fields:
            report.add("rpc", name, "SKIP",
                       "requires fields: " + ",".join(fields))
            continue
        if not (read_only or leaf in {"status", "get_health"}):
            report.add("rpc", name, "SKIP", "not a status-style read")
            continue
        invoke = rpc.get("invoke_path")
        if not invoke:
            report.add("rpc", name, "FAIL", "no invoke_path")
            continue
        status, body = post(base + invoke, {}, timeout)
        if status != 200:
            report.add("rpc", name, "FAIL", f"HTTP {status}")
            continue
        report.add("rpc", name, "PASS", f"{len(body)} bytes")


async def open_stream(url: str, request: dict[str, Any]) -> str | None:
    import websockets
    async with websockets.connect(url, open_timeout=STREAM_TIMEOUT) as socket:
        await socket.send(json.dumps(request))
        message = await asyncio.wait_for(socket.recv(), timeout=STREAM_TIMEOUT)
        return message if isinstance(message, str) else f"{len(message)} bytes"


def check_streams(catalog: dict[str, Any], base: str, report: Report,
                  only: set[str] | None = None) -> None:
    ws_base = base.replace("https://", "wss://", 1).replace("http://", "ws://", 1)
    for stream in catalog.get("streams", []):
        name = f"{stream['provider_id']} {stream['contract_id'].rsplit('/', 1)[-1]}"
        if only and stream["contract_id"] not in only:
            report.add("stream", name, "SKIP", "filtered")
            continue
        if stream.get("status") != "ready":
            report.add("stream", name, "SKIP", f"status={stream.get('status')}")
            continue
        if stream.get("stream_mode") != "rpc_server_stream":
            report.add("stream", name, "SKIP",
                       f"unsupported mode {stream.get('stream_mode')}")
            continue
        fields = required_fields(stream)
        if fields:
            report.add("stream", name, "SKIP",
                       "requires fields: " + ",".join(fields))
            continue
        path = stream.get("stream_path")
        if not path:
            report.add("stream", name, "FAIL", "no stream_path")
            continue
        try:
            message = asyncio.run(open_stream(ws_base + path, {}))
            if message is None:
                report.add("stream", name, "SKIP", "stream closed without events")
                continue
        except asyncio.TimeoutError:
            if stream["contract_id"].rsplit("/", 1)[-1] in EVENT_STREAMS:
                report.add("stream", name, "SKIP", "no event within 3s")
            else:
                report.add("stream", name, "FAIL", "no frame within 3s")
            continue
        except Exception as exc:  # noqa: BLE001 - smoke reports the first line
            report.add("stream", name, "FAIL",
                       f"{type(exc).__name__}: {first_line(exc)}")
            continue
        report.add("stream", name, "PASS", f"first frame {len(message)} chars")


def main() -> int:
    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("--gateway", default="http://127.0.0.1:7870")
    parser.add_argument("--timeout", type=float, default=10.0)
    parser.add_argument("--json", action="store_true")
    parser.add_argument("--allow-writes", action="store_true")
    parser.add_argument("--allow-publish", action="store_true")
    parser.add_argument("--stream", action="append", default=[],
                        help="limit stream checks to this contract id (repeatable)")
    args = parser.parse_args()

    base = args.gateway.rstrip("/")
    try:
        status, body, _ = get(base + "/api/v1/catalog", args.timeout)
    except OSError as exc:
        print(f"gateway unreachable: {exc}", file=sys.stderr)
        return 2
    if status != 200:
        print(f"catalog HTTP {status}", file=sys.stderr)
        return 2
    catalog = json.loads(body)

    report = Report()
    if not catalog.get("discovery_ok"):
        report.add("catalog", "discovery", "FAIL", "Atlas discovery unavailable")
    check_sources(catalog, base, args.timeout, report)
    check_queries(catalog, base, args.timeout, report)
    check_read_rpcs(catalog, base, args.timeout, report, args.allow_writes)
    check_streams(catalog, base, report, set(args.stream) or None)

    for input_entry in catalog.get("inputs", []):
        name = f"{input_entry['provider_id']} {input_entry['contract_id'].rsplit('/', 1)[-1]}"
        if not args.allow_publish:
            report.add("input", name, "SKIP", "publishing disabled (use --allow-publish)")
            continue
        report.add("input", name, "SKIP", "publish needs an explicit payload")

    counts = report.counts()
    if args.json:
        print(json.dumps({"gateway": base, "counts": counts, "rows": report.rows},
                         indent=2, ensure_ascii=False))
    else:
        for row in report.rows:
            detail = f" · {row['detail']}" if row["detail"] else ""
            print(f"{row['status']:4} {row['section']:7} {row['name']}{detail}")
        print(f"\n{counts['PASS']} PASS · {counts['FAIL']} FAIL · {counts['SKIP']} SKIP")
    return 1 if counts["FAIL"] else 0


if __name__ == "__main__":
    sys.exit(main())

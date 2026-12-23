"""Opt-in browser access to the isolated room. No ROS ports or robot NICs are shared."""

import asyncio
import os
import signal
import socket
import subprocess
import sys
from pathlib import Path

from room import require_isolation

CLOSE = Path(os.environ["GO2_INDOOR_HOME"]) / "close-interactive"

ENDPOINTS = {"CLIENT": 7860, "MAP": 8091}


def enter_sandbox():
    # Keep only two inbound localhost listeners across exec and unshare-net.
    # Dynamic ports let an existing desktop Client continue to run untouched.
    listeners = []
    for name in ENDPOINTS:
        listener = socket.create_server(("127.0.0.1", 0))
        listeners.append(listener)
        os.environ[f"GO2_DEMO_{name}_FD"] = str(listener.fileno())
    # Keep Ctrl+C on the terminal side so the namespace can run rbnx
    # shutdown and close active WebSockets before bwrap exits.
    signal.signal(signal.SIGTERM, signal.default_int_handler)
    child = subprocess.Popen(
        ["bwrap", *sys.argv[1:]],
        start_new_session=True,
        pass_fds=[sock.fileno() for sock in listeners],
    )
    for listener in listeners:
        listener.close()
    try:
        return child.wait()
    except KeyboardInterrupt:
        CLOSE.touch()
        return child.wait()


async def relay(reader, writer, port):
    async def copy(source, target):
        try:
            while chunk := await source.read(65536):
                target.write(chunk)
                await target.drain()
        except ConnectionError:
            pass
        finally:
            target.close()

    try:
        upstream, stream = await asyncio.open_connection("127.0.0.1", port)
    except OSError:
        writer.close()
        return
    await asyncio.gather(copy(reader, stream), copy(upstream, writer))


async def serve(children):
    require_isolation()
    servers = []
    try:
        for name, port in ENDPOINTS.items():
            sock = socket.socket(fileno=int(os.environ.pop(f"GO2_DEMO_{name}_FD")))
            sock.set_inheritable(False)
            host, outside = sock.getsockname()
            server = await asyncio.start_server(
                lambda r, w, p=port: relay(r, w, p), sock=sock
            )
            servers.append(server)
            print(f"SIM · {name} · http://{host}:{outside}/", flush=True)
        print("仿真已就绪。试试「有哪些地点」「经过入口和转角，最后到房间」。Ctrl+C 结束。")
        while not CLOSE.exists():
            for child in children:
                if child.poll() is not None:
                    raise RuntimeError(f"{child.args} exited during the interactive demo")
            await asyncio.sleep(0.5)
    finally:
        for server in servers:
            server.close()
            await server.wait_closed()


if __name__ == "__main__":
    sys.exit(enter_sandbox())

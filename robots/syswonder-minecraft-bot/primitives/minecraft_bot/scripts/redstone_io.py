#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Control generic Robonix redstone I/O blocks and read redstone signals."""
from __future__ import annotations

import argparse
import json
import math
import os
import socket
import sys
import time
import uuid

VALID_SIDES = frozenset(("north", "south", "east", "west", "up", "down"))
VALID_READ_FIELDS = frozenset((
    "signal",
    "emitted_signal",
    "best_neighbor_signal",
    "direct_signal",
    "analog_output",
))
DEFAULT_DIMENSION = "minecraft:overworld"
DEFAULT_PORT = 25577
DEFAULT_CLIENT_PORT = 25576
MAX_DIMENSION_LEN = 128
MAX_RESPONSE_BYTES = 8 * 1024 * 1024


def _require_int(value: object, name: str, minimum: int, maximum: int) -> int:
    if isinstance(value, bool) or not isinstance(value, int) or not minimum <= value <= maximum:
        raise ValueError(f"{name} must be an integer within [{minimum}, {maximum}]")
    return value


def _require_bool(value: object, name: str) -> bool:
    if not isinstance(value, bool):
        raise ValueError(f"{name} must be a boolean")
    return value


def _require_finite_range(
    value: object,
    name: str,
    minimum: float,
    maximum: float | None = None,
    *,
    strict_min: bool = False,
) -> float:
    if isinstance(value, bool) or not isinstance(value, (int, float)):
        raise ValueError(f"{name} must be a finite number")
    number = float(value)
    if not math.isfinite(number):
        raise ValueError(f"{name} must be finite")
    if strict_min:
        if number <= minimum:
            raise ValueError(f"{name} must be > {minimum}")
    elif number < minimum:
        raise ValueError(f"{name} must be >= {minimum}")
    if maximum is not None and number > maximum:
        raise ValueError(f"{name} must be <= {maximum}")
    return number


def _require_pos(position: list[int] | tuple[int, int, int]) -> tuple[int, int, int]:
    if not isinstance(position, (list, tuple)) or len(position) != 3:
        raise ValueError("position must contain exactly 3 integer coordinates")
    return (
        _require_int(position[0], "x", -(2**31), 2**31 - 1),
        _require_int(position[1], "y", -(2**31), 2**31 - 1),
        _require_int(position[2], "z", -(2**31), 2**31 - 1),
    )


def _require_dimension(dimension: object) -> str:
    if not isinstance(dimension, str) or not dimension or len(dimension) > MAX_DIMENSION_LEN:
        raise ValueError(f"dimension must be a non-empty string up to {MAX_DIMENSION_LEN} characters")
    return dimension


def _parse_port_env(name: str, default: int) -> int:
    raw = os.environ.get(name)
    if raw is None or raw == "":
        return default
    try:
        port = int(raw.strip())
    except ValueError as exc:
        raise ValueError(f"{name} must be an integer within [1, 65535]") from exc
    if not 1 <= port <= 65535:
        raise ValueError(f"{name} must be an integer within [1, 65535]")
    return port


class RedstoneClient:
    """JSON-lines TCP client for the dedicated-server or client loopback redstone protocol."""

    def __init__(self, port: int = DEFAULT_PORT, timeout: float = 10.0, host: str = "127.0.0.1"):
        self.port = _require_int(port, "port", 1, 65535)
        self.timeout = _require_finite_range(timeout, "timeout", 0.0, 60.0, strict_min=True)
        if not isinstance(host, str) or not host:
            raise ValueError("host must be a non-empty string")
        self.host = host

    def request(self, payload: dict) -> dict:
        request_id = str(uuid.uuid4())
        encoded = json.dumps({"id": request_id, **payload}).encode("utf-8") + b"\n"
        with socket.create_connection((self.host, self.port), timeout=self.timeout) as connection:
            connection.sendall(encoded)
            with connection.makefile("rb") as stream:
                line = stream.readline(MAX_RESPONSE_BYTES + 1)
        if not line.endswith(b"\n") or len(line) > MAX_RESPONSE_BYTES:
            raise RuntimeError("Mod response is incomplete or too large")
        response = json.loads(line)
        if response.get("id") != request_id:
            raise RuntimeError("Mod response id mismatch")
        if response.get("ok") is not True:
            raise RuntimeError(response.get("error", {}).get("message", "Mod command failed"))
        return response["result"]

    def read_signal(
        self,
        position: list[int] | tuple[int, int, int],
        dimension: str = DEFAULT_DIMENSION,
    ) -> dict:
        x, y, z = _require_pos(position)
        dim = _require_dimension(dimension)
        return self.request({"cmd": "redstone_read", "dimension": dim, "x": x, "y": y, "z": z})

    def io(
        self,
        position: list[int] | tuple[int, int, int],
        dimension: str = DEFAULT_DIMENSION,
    ) -> RedstoneIo:
        return RedstoneIo(self, position, dimension)

    def list_blocks(self, client_port: int = DEFAULT_CLIENT_PORT, timeout: float | None = None) -> list[dict]:
        obs_timeout = self.timeout if timeout is None else timeout
        observer = RedstoneClient(port=client_port, timeout=obs_timeout, host=self.host)
        observation = observer.request({"cmd": "observe"})
        return [
            dict(id=block["id"], name=block["name"])
            for block in observation["semanticBlocks"]
            if block["name"] == "robonix_minecraft:redstone_io"
        ]


class RedstoneIo:
    """Handle for one placed robonix_minecraft:redstone_io block."""

    def __init__(
        self,
        client: RedstoneClient,
        position: list[int] | tuple[int, int, int],
        dimension: str = DEFAULT_DIMENSION,
    ):
        self.client = client
        x, y, z = _require_pos(position)
        self.position = (x, y, z)
        self.dimension = _require_dimension(dimension)
        self.address = {"dimension": self.dimension, "x": x, "y": y, "z": z}

    def get(self) -> dict:
        return self.client.request({"cmd": "redstone_io_get", **self.address})

    def set_power(self, power: int) -> dict:
        level = _require_int(power, "power", 0, 15)
        return self.client.request({"cmd": "redstone_io_set", **self.address, "power": level})

    def set(self, powered: bool) -> dict:
        flag = _require_bool(powered, "powered")
        return self.client.request({"cmd": "redstone_io_set", **self.address, "powered": flag})

    def wait_ticks(self, start: int, ticks: int, timeout: float = 10.0, canceled=None) -> dict:
        wait_timeout = _require_finite_range(timeout, "timeout", 0.0, strict_min=True)
        tick_count = _require_int(ticks, "ticks", 0, 2000)
        deadline = time.monotonic() + wait_timeout
        while time.monotonic() < deadline:
            if canceled is not None and canceled.is_set():
                raise RuntimeError("redstone operation stopped")
            state = self.get()
            if state["game_time"] >= start + tick_count:
                return state
            time.sleep(0.05)
        raise TimeoutError("server ticks did not advance; keep the server running and an integrated world unpaused")

    def pulse(
        self,
        ticks: int = 4,
        power: int = 15,
        timeout: float = 10.0,
        canceled=None,
    ) -> dict:
        tick_count = _require_int(ticks, "ticks", 2, 200)
        level = _require_int(power, "power", 1, 15)
        pulse_timeout = _require_finite_range(timeout, "timeout", 0.1, 60.0)
        state = self.set_power(0)
        self.wait_ticks(state["game_time"], 2, pulse_timeout, canceled)
        primary_error: BaseException | None = None
        try:
            state = self.set_power(level)
            return self.wait_ticks(state["game_time"], tick_count, pulse_timeout, canceled)
        except BaseException as exc:
            primary_error = exc
            raise
        finally:
            try:
                self.set_power(0)
            except Exception as reset_error:
                if primary_error is None:
                    raise
                print(
                    f"[redstone-io] warning: failed to reset output after error: {reset_error}",
                    file=sys.stderr,
                    flush=True,
                )

    def wait_input(
        self,
        min_signal: int = 1,
        max_signal: int = 15,
        side: str | None = None,
        timeout: float = 10.0,
        poll_interval: float = 0.05,
        canceled=None,
    ) -> dict:
        lo = _require_int(min_signal, "min_signal", 0, 15)
        hi = _require_int(max_signal, "max_signal", 0, 15)
        if lo > hi:
            raise ValueError("min_signal must be <= max_signal")
        if side is not None and side not in VALID_SIDES:
            raise ValueError(f"side must be one of {sorted(VALID_SIDES)}")
        wait_timeout = _require_finite_range(timeout, "timeout", 0.0, strict_min=True)
        interval = _require_finite_range(poll_interval, "poll_interval", 0.0, strict_min=True)
        deadline = time.monotonic() + wait_timeout
        while True:
            if canceled is not None and canceled.is_set():
                raise RuntimeError("redstone input wait stopped")
            state = self.get()
            if side is not None:
                inputs = state["inputs"]
                if side not in inputs:
                    raise ValueError(
                        f"side '{side}' is the output face (facing={state.get('facing')}) and is not an input"
                    )
                value = inputs[side]
            else:
                value = state["input_signal"]
            if lo <= value <= hi:
                return state
            remaining = deadline - time.monotonic()
            if remaining <= 0:
                target = f"side {side}" if side is not None else "any input side"
                raise TimeoutError(
                    f"timed out waiting for {target} signal in [{lo}, {hi}] (last={value})"
                )
            time.sleep(min(interval, remaining))


def wait_signal(
    client: RedstoneClient,
    position: list[int] | tuple[int, int, int],
    min_signal: int = 1,
    max_signal: int = 15,
    dimension: str = DEFAULT_DIMENSION,
    timeout: float = 10.0,
    poll_interval: float = 0.05,
    canceled=None,
    field: str = "signal",
) -> dict:
    if field not in VALID_READ_FIELDS:
        raise ValueError(f"field must be one of {sorted(VALID_READ_FIELDS)}")
    lo = _require_int(min_signal, "min_signal", 0, 15)
    hi = _require_int(max_signal, "max_signal", 0, 15)
    if lo > hi:
        raise ValueError("min_signal must be <= max_signal")
    pos = _require_pos(position)
    dim = _require_dimension(dimension)
    wait_timeout = _require_finite_range(timeout, "timeout", 0.0, strict_min=True)
    interval = _require_finite_range(poll_interval, "poll_interval", 0.0, strict_min=True)
    deadline = time.monotonic() + wait_timeout
    while True:
        if canceled is not None and canceled.is_set():
            raise RuntimeError("redstone signal wait stopped")
        state = client.read_signal(pos, dim)
        value = state.get(field)
        if value is None:
            raise ValueError(f"block {state.get('block')} has no '{field}' value")
        if lo <= value <= hi:
            return state
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise TimeoutError(f"timed out waiting for {field} in [{lo}, {hi}] (last={value})")
        time.sleep(min(interval, remaining))


def main() -> None:
    try:
        default_port = _parse_port_env("RBNX_MINECRAFT_ELEVATOR_PORT", DEFAULT_PORT)
    except ValueError as error:
        print(f"error: {error}", file=sys.stderr)
        raise SystemExit(2) from error

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument(
        "action",
        choices=("list", "get", "set", "on", "off", "pulse", "read", "wait-input", "wait-signal"),
    )
    parser.add_argument("--pos", type=int, nargs=3, metavar=("X", "Y", "Z"))
    parser.add_argument("--dimension", default=DEFAULT_DIMENSION)
    parser.add_argument("--port", type=int, default=default_port)
    parser.add_argument("--host", default="127.0.0.1")
    parser.add_argument("--client-port", type=int, default=DEFAULT_CLIENT_PORT)
    parser.add_argument("--power", type=int, help="analog output level (0..15 for set, 1..15 for pulse)")
    parser.add_argument("--ticks", type=int, default=4, help="pulse duration in game ticks (2..200)")
    parser.add_argument("--min-signal", type=int, default=1, help="minimum matching signal (0..15)")
    parser.add_argument("--max-signal", type=int, default=15, help="maximum matching signal (0..15)")
    parser.add_argument("--side", choices=sorted(VALID_SIDES), help="specific input face for wait-input")
    parser.add_argument(
        "--field",
        choices=sorted(VALID_READ_FIELDS),
        default="signal",
        help="redstone_read field to match for wait-signal",
    )
    parser.add_argument("--poll-interval", type=float, default=0.05)
    parser.add_argument("--timeout", type=float, default=10.0)
    args = parser.parse_args()

    try:
        client = RedstoneClient(port=args.port, timeout=args.timeout, host=args.host)
        if args.action == "list":
            result: object = client.list_blocks(client_port=args.client_port, timeout=args.timeout)
        else:
            if args.pos is None:
                parser.error(f"--pos is required for {args.action}")
            if args.action == "read":
                result = client.read_signal(args.pos, args.dimension)
            elif args.action == "wait-signal":
                result = wait_signal(
                    client,
                    args.pos,
                    min_signal=args.min_signal,
                    max_signal=args.max_signal,
                    dimension=args.dimension,
                    timeout=args.timeout,
                    poll_interval=args.poll_interval,
                    field=args.field,
                )
            else:
                handle = client.io(args.pos, args.dimension)
                if args.action == "get":
                    result = handle.get()
                elif args.action == "set":
                    if args.power is None:
                        parser.error("--power is required for set")
                    result = handle.set_power(args.power)
                elif args.action == "on":
                    result = handle.set(True)
                elif args.action == "off":
                    result = handle.set(False)
                elif args.action == "pulse":
                    pulse_power = 15 if args.power is None else args.power
                    result = handle.pulse(ticks=args.ticks, power=pulse_power, timeout=args.timeout)
                elif args.action == "wait-input":
                    result = handle.wait_input(
                        min_signal=args.min_signal,
                        max_signal=args.max_signal,
                        side=args.side,
                        timeout=args.timeout,
                        poll_interval=args.poll_interval,
                    )
                else:
                    parser.error(f"unsupported action: {args.action}")
    except (OSError, ValueError, KeyError, RuntimeError) as error:
        parser.exit(1, f"{error}\n")
    print(json.dumps(result, ensure_ascii=False, indent=2))


if __name__ == "__main__":
    main()

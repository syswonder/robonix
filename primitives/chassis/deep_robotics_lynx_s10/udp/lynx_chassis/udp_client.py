# SPDX-License-Identifier: Apache-2.0
"""UDP transport for the DeepRobotics Lynx chassis protocol."""

import json
import socket
import threading
from datetime import datetime
from pathlib import Path
from typing import Any

from .pkg_tool import (
    JSON_FMT,
    TWO_BYTES_MAX,
    build_json_pl,
    build_packet,
    parse_apdu,
    parse_int,
)

LOG_FILE_MAP = {
    (0x00100064, 0x00F00000): "basic_status.jsonl",
    (0x00100001, 0x00F00000): "motion_status.jsonl",
    (0x00100002, 0x00F00000): "device_status.jsonl",
    (0x0010007F, 0x00F00000): "error_status.jsonl",
}


class UDPClient:
    """Send commands to the robot and record asynchronous status replies."""

    def __init__(
        self,
        ip: str,
        port: int,
        local_ip: str = "0.0.0.0",
        local_port: int = 0,
        timeout: float = 0.5,
        log_dir: str = "./udp_logs/",
    ):
        self.ip = ip
        self.port = port
        self.timeout = timeout
        self.packet_id = 0
        self.sock = socket.socket(socket.AF_INET, socket.SOCK_DGRAM)
        self.sock.bind((local_ip, local_port))
        self.sock.settimeout(timeout)
        self._send_lock = threading.Lock()

        self.log_dir = Path(log_dir)
        self.log_dir.mkdir(parents=True, exist_ok=True)

        self._recv_stop_ent = threading.Event()
        self._recv_thd = threading.Thread(target=self._recv_loop, daemon=True)

        self._recv_thd.start()
        print(
            "[UDP] client started: "
            f"local={self.sock.getsockname()}, "
            f"target={self.ip}:{self.port}"
        )

    def _send_udp_packet(self, packet: bytes) -> None:
        with self._send_lock:
            self.sock.sendto(packet, (self.ip, self.port))

    def _send_udp(self, inst_type: str, items: dict[str, Any]) -> None:
        payload = build_json_pl(items, inst_type)
        packet = build_packet(payload, JSON_FMT, self.packet_id)
        self.packet_id = (self.packet_id + 1) % TWO_BYTES_MAX
        self._send_udp_packet(packet)

    def decode_udp_response(
        self,
        response: Any,
    ) -> dict[str, Any] | None:
        """Decode a raw datagram, an address tuple, a dict, or a JSON string."""
        # socket.recvfrom() returns a (packet, address) tuple.
        if isinstance(response, tuple):
            if not response:
                raise ValueError("UDP response tuple is empty")
            response = response[0]
        if response is None:
            return None
        if isinstance(response, dict):
            return response
        if isinstance(response, bytearray):
            response = bytes(response)
        if isinstance(response, bytes):
            return parse_apdu(response)
        # Also accept callers that already stripped the protocol header.
        if isinstance(response, str):
            try:
                data = json.loads(response)
            except json.JSONDecodeError as exc:
                raise ValueError(
                    f"response string is not valid JSON: {response[:200]!r}"
                ) from exc

            if not isinstance(data, dict):
                raise ValueError("top-level JSON response must be an object")
            return data
        raise TypeError(
            "unsupported UDP response type: " f"{type(response).__name__}"
        )

    def _recv_loop(self) -> None:
        print("[UDP] receive thread started")

        while not self._recv_stop_ent.is_set():
            try:
                packet, address = self.sock.recvfrom(65535)
            except socket.timeout:
                continue
            except OSError:
                # close() can make the blocking recvfrom() raise OSError.
                if self._recv_stop_ent.is_set():
                    break
                raise

            try:
                data = self.decode_udp_response(packet)
                if data is None:
                    continue
                self._write_response_log(data=data, address=address)
            except Exception as exc:
                print(f"[UDP] failed to parse received datagram: {exc}")
                self._write_decode_error(
                    packet=packet,
                    address=address,
                    error=exc,
                )

        print("[UDP] receive thread exited")

    def _get_msg_key(self, data: dict[str, Any]) -> tuple[int, int]:
        patrol_dev = data.get("PatrolDevice")
        if not isinstance(patrol_dev, dict):
            raise ValueError(
                "UDP response is missing a PatrolDevice object"
            )

        msg_type = parse_int(patrol_dev.get("Type"))
        cmd = parse_int(patrol_dev.get("Command"))
        return msg_type, cmd

    def _get_log_path(self, msg_type: int, cmd: int) -> Path:
        filename = LOG_FILE_MAP.get((msg_type, cmd))
        if filename is None:
            filename = f"type_{msg_type:08X}_cmd_{cmd:08X}.log"
        return self.log_dir / filename

    def _write_response_log(
        self,
        data: dict[str, Any],
        address: tuple[str, int],
    ) -> None:
        msg_type, command = self._get_msg_key(data)
        log_path = self._get_log_path(msg_type, command)

        record = {
            "receive_time": datetime.now().isoformat(timespec="milliseconds"),
            "source": f"{address[0]}:{address[1]}",
            "type": f"0x{msg_type:08x}",
            "command": f"0x{command:08x}",
            "data": data,
        }

        # Append one JSON object per line so high-rate status traffic is easy
        # to inspect and parse afterward.
        with log_path.open(mode="a", encoding="utf-8") as file:
            file.write(json.dumps(record, ensure_ascii=False))
            file.write("\n")

    def _write_decode_error(
        self,
        packet: bytes,
        address: tuple[str, int],
        error: Exception,
    ) -> None:
        """Persist an undecodable datagram to diagnose framing problems."""
        log_path = self.log_dir / "decode_error.jsonl"

        record = {
            "receive_time": datetime.now().isoformat(timespec="milliseconds"),
            "source": f"{address[0]}:{address[1]}",
            "error": str(error),
            "packet_length": len(packet),
            "packet_hex": packet.hex(" "),
        }

        with log_path.open(mode="a", encoding="utf-8") as file:
            file.write(json.dumps(record, ensure_ascii=False))
            file.write("\n")

    def close(self) -> None:
        self._recv_stop_ent.set()

        try:
            self.sock.close()
        except OSError:
            pass

        if self._recv_thd.is_alive() and self._recv_thd is not threading.current_thread():
            self._recv_thd.join(timeout=1.5)

        print("[UDP] client closed")

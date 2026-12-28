# SPDX-License-Identifier: Apache-2.0

import json
import struct
from datetime import datetime
from typing import Any

HEADER_STRUCT = struct.Struct("<4sHHBBB5s")
HEADER_SIZE = HEADER_STRUCT.size
SYNC = b"\xEB\x91\xEB\x90"
VERSION = 1
JSON_FMT = 0x01
XML_FMT = 0x00
RESERVED = b"\x00" * 5
TWO_BYTES_MAX = 65535

INST_TYPE_CMD_MAP = {
    "Heart_Beat": (0x00100064, 0x00000005),
    "Motion_Sta_Chge": (0x00100001, 0x00200002),
    "Motion_Gait_Chge": (0x00100001, 0x00300002),
    "Motion_Ctrl": (0x00100001, 0x00100002),
    "Real_Motion_Ctrl": (0x00100001, 0x00110002),
    "Current_State": (0x00100064, 0x00F00000),
}

MOTION_STATE_NAMES = {
    -2: "software emergency stop",
    0: "default state",
    1: "standing state",
    2: "joint damping state",
    3: "boot damping state",
    4: "lying-down state",
    5: "zero-calibration state",
    16: "wheeled mobility state",
    17: "RL control state",
    0x1001: "damped lying-down state",
}


def parse_int(value: Any) -> int:
    """Parse an integer from an int or a decimal or hexadecimal string."""
    if isinstance(value, bool):
        return int(value)

    if isinstance(value, int):
        return value

    if isinstance(value, str):
        text = value.strip().replace(" ", "")

        if not text:
            raise ValueError("integer value is empty")

        return int(text, 0)

    raise TypeError(f"cannot convert {type(value).__name__} to int")


def parse_bool(value: Any) -> bool:
    if isinstance(value, bool):
        return value

    if isinstance(value, int):
        return value != 0

    if isinstance(value, str):
        text = value.strip().lower()

        if text in {"true", "1", "yes"}:
            return True

        if text in {"false", "0", "no"}:
            return False

    raise ValueError(f"cannot parse boolean value: {value!r}")


def build_packet(payload: bytes, fmt_type: int, packet_id: int) -> bytes:
    payload_len = len(payload)
    header = HEADER_STRUCT.pack(
        SYNC,
        payload_len,
        packet_id,
        fmt_type,
        0,  # Current packet index in the range 0-255.
        VERSION,
        RESERVED,
    )
    return header + payload


def build_json_pl(items: dict[str, Any], inst: str) -> bytes:
    """Build the JSON body and protocol header fields for a Lynx command."""
    inst_type, inst_cmd = INST_TYPE_CMD_MAP[inst]
    body = {
        "PatrolDevice": {
            "Type": inst_type,
            "Command": inst_cmd,
            "Time": datetime.now().strftime("%Y-%m-%d %H:%M:%S"),
            "Items": items,
        }
    }
    json_text = json.dumps(
        body,
        ensure_ascii=False,
        separators=(",", ":"),
    )
    return json_text.encode("utf-8")


def parse_apdu(packet: bytes) -> dict[str, Any]:
    """Parse a 16-byte Lynx UDP header followed by a JSON ASDU."""
    if not isinstance(packet, bytes):
        raise TypeError(
            f"packet must be bytes, got {type(packet).__name__}"
        )

    if len(packet) < HEADER_SIZE:
        raise ValueError(
            f"UDP packet is too short: {len(packet)} bytes, "
            f"expected at least {HEADER_SIZE}"
        )

    (
        sync,
        asdu_length,
        message_id,
        asdu_format,
        packet_index,
        version,
        reserved,
    ) = HEADER_STRUCT.unpack_from(packet)

    if sync != SYNC:
        raise ValueError(
            "invalid sync marker: "
            f"expected={SYNC.hex(' ')}, actual={sync.hex(' ')}"
        )

    asdu_start = HEADER_SIZE
    asdu_end = asdu_start + asdu_length

    if len(packet) < asdu_end:
        raise ValueError(
            "UDP packet is shorter than its header declares: "
            f"ASDU length={asdu_length}, available={len(packet) - HEADER_SIZE}"
        )

    asdu_bytes = packet[asdu_start:asdu_end]

    print(
        "[UDP] "
        f"id={message_id} "
        f"format={asdu_format} "
        f"packet={packet_index} "
        f"version={version} "
        f"asdu_len={asdu_length}"
    )

    if asdu_format == JSON_FMT:
        try:
            # utf-8-sig also accepts an optional UTF-8 BOM.
            asdu_text = asdu_bytes.decode("utf-8-sig")
        except UnicodeDecodeError as exc:
            raise ValueError(
                "protocol header parsed, but the ASDU is not valid UTF-8; "
                f"first 32 bytes: {asdu_bytes[:32].hex(' ')}"
            ) from exc

        try:
            data = json.loads(asdu_text)
        except json.JSONDecodeError as exc:
            raise ValueError(
                f"ASDU is not valid JSON: {asdu_text[:200]!r}"
            ) from exc

        if not isinstance(data, dict):
            raise ValueError("the JSON ASDU must be a top-level object")

        return data

    if asdu_format == XML_FMT:
        raise NotImplementedError("XML ASDU parsing is not implemented")

    raise ValueError(f"unknown ASDU format: 0x{asdu_format:02x}")


def hex_dump(data: bytes, width: int = 16) -> str:
    """Format data like a packet inspector with offset, hex, and ASCII."""
    lines: list[str] = []

    for offset in range(0, len(data), width):
        chunk = data[offset : offset + width]

        hex_part = " ".join(f"{byte:02x}" for byte in chunk)
        hex_part = hex_part.ljust(width * 3 - 1)

        ascii_part = "".join(
            chr(byte) if 32 <= byte <= 126 else "." for byte in chunk
        )

        lines.append(f"{offset:04x}  {hex_part}  |{ascii_part}|")

    return "\n".join(lines)


def print_field(
    name: str,
    offset: int,
    raw: bytes,
    value: Any,
    description: str = "",
) -> None:
    """Print one field of a protocol header."""
    end_offset = offset + len(raw) - 1
    offset_text = f"{offset}" if offset == end_offset else f"{offset}-{end_offset}"

    raw_text = raw.hex(" ")

    print(
        f"{offset_text:<7} "
        f"{name:<14} "
        f"{len(raw):<4} "
        f"{raw_text:<18} "
        f"{str(value):<20} "
        f"{description}"
    )


def inspect_packet(packet: bytes) -> None:
    """Print a packet and its header fields for manual inspection."""
    print("=" * 90)
    print("Packet inspection")
    print("=" * 90)

    if len(packet) < HEADER_STRUCT.size:
        print(
            f"Error: the complete packet is only {len(packet)} bytes, "
            f"smaller than the fixed header of {HEADER_STRUCT.size} bytes"
        )
        return

    header = packet[: HEADER_STRUCT.size]

    (
        sync,
        payload_len,
        packet_id,
        fmt_type,
        packet_index,
        version,
        reserved,
    ) = HEADER_STRUCT.unpack(header)

    payload = packet[HEADER_STRUCT.size :]
    expected_total_len = HEADER_STRUCT.size + payload_len

    print(f"Fixed header length: {HEADER_STRUCT.size} bytes")
    print(f"ASDU length from header: {payload_len} bytes")
    print(f"Actual ASDU length: {len(payload)} bytes")
    print(f"Expected total packet length: {expected_total_len} bytes")
    print(f"Actual total packet length: {len(packet)} bytes")

    if len(packet) == expected_total_len:
        print("Length check: OK")
    else:
        print("Length check: FAILED")

    print()
    print("1. Header fields")
    print("-" * 90)
    print(
        f"{'Offset':<7} "
        f"{'Field':<14} "
        f"{'Size':<4} "
        f"{'Raw bytes':<18} "
        f"{'Value':<20} "
        f"Description"
    )
    print("-" * 90)

    print_field(
        name="Sync marker",
        offset=0,
        raw=header[0:4],
        value=sync.hex(" "),
        description=(
            "OK" if sync == SYNC else f"invalid, expected {SYNC.hex(' ')}"
        ),
    )

    print_field(
        name="ASDU length",
        offset=4,
        raw=header[4:6],
        value=payload_len,
        description=f"little-endian integer, 0x{payload_len:04x}",
    )

    print_field(
        name="Packet ID",
        offset=6,
        raw=header[6:8],
        value=packet_id,
        description=f"little-endian integer, 0x{packet_id:04x}",
    )

    fmt_description = {
        XML_FMT: "XML",
        JSON_FMT: "JSON",
    }.get(fmt_type, "unknown format")

    print_field(
        name="ASDU format",
        offset=8,
        raw=header[8:9],
        value=f"0x{fmt_type:02x}",
        description=fmt_description,
    )

    print_field(
        name="Packet index",
        offset=9,
        raw=header[9:10],
        value=packet_index,
        description="starts at 0",
    )

    print_field(
        name="Protocol version",
        offset=10,
        raw=header[10:11],
        value=f"0x{version:02x}",
        description=(
            "OK" if version == VERSION else f"does not match local version {VERSION}"
        ),
    )

    print_field(
        name="Reserved",
        offset=11,
        raw=header[11:16],
        value=reserved.hex(" "),
        description=(
            "all zero" if reserved == RESERVED else "contains a non-zero byte"
        ),
    )

    print()
    print("2. 16-byte header")
    print("-" * 90)
    print(header.hex(" "))

    print()
    print("Grouped by field:")
    print(
        f"{header[0:4].hex(' ')}  | "
        f"{header[4:6].hex(' ')}  | "
        f"{header[6:8].hex(' ')}  | "
        f"{header[8:9].hex(' ')}  | "
        f"{header[9:10].hex(' ')}  | "
        f"{header[10:11].hex(' ')}  | "
        f"{header[11:16].hex(' ')}"
    )

    print("SYNC         | LEN   | ID    | FMT | IDX | VER | RESERVED")

    print()
    print("3. ASDU body")
    print("-" * 90)

    if fmt_type == JSON_FMT:
        try:
            json_text = payload.decode("utf-8")
            json_obj = json.loads(json_text)

            print("UTF-8 JSON:")
            print(json.dumps(json_obj, ensure_ascii=False, indent=2))
        except UnicodeDecodeError as exc:
            print(f"JSON UTF-8 decoding failed: {exc}")
            print(payload.hex(" "))
        except json.JSONDecodeError as exc:
            print(f"JSON parsing failed: {exc}")
            print("Raw text:")
            print(payload.decode("utf-8", errors="replace"))

    elif fmt_type == XML_FMT:
        print(payload.decode("utf-8", errors="replace"))

    else:
        print("Unknown ASDU format; raw hexadecimal output:")
        print(payload.hex(" "))

    print()
    print("4. Complete packet in hexadecimal")
    print("-" * 90)
    print(packet.hex(" "))

    print()
    print("5. Complete packet hex dump")
    print("-" * 90)
    print(hex_dump(packet))
    print("=" * 90)

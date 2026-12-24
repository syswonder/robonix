"""plc_sdk

Corresponds to the PLC-side POU: ``POUS/TcpServer.XML``. Standard library only
(socket / struct / math), Python >= 3.10.

Two layers:

- ``protocol``: byte layout, CRC16-Modbus, payload packing, incremental frame
  splitting. The single authoritative definition.
- ``client``  : ``RobonixClient``, a synchronous frame-by-frame handshake over
  one TCP connection, returning ``Result``.


Usage::

    from plc_sdk import RobonixClient, MCS, ACS

    with RobonixClient("192.168.0.104", 2000) as plc:
        r = plc.ping()
        if not r.ok:
            raise SystemExit(r.line())

        plc.power_on()
        cur = plc.read_pos(MCS)
        if cur.ok:
            print(cur.values)                     # (x, y, z, rx, ry, rz) mm / deg

        r = plc.move((650.0, 336.0, -61.0, 53.0, 66.0, -74.0), MCS,
                     timeout=plc.estimate_move_timeout(cur.values, (650, 336, -61, 53, 66, -74)))
        print(r.line())
    # Exiting the with-block automatically sends 0x0A to close the session
"""

from .client import (
    DEFAULT_PORT,
    PlcError,
    PlcLinkError,
    PlcTimeout,
    Result,
    RobonixClient,
    TE_BAD_ARG,
    TE_BAD_REPLY,
    TE_FORBIDDEN,
    TE_LINK,
    TE_OK,
    TE_QUEUE_FULL,
    TE_SEND,
    TE_TEXT,
    TE_TIMEOUT,
    format_position,
    parse_position,
)
from .protocol import (
    COORD_SYSTEM_ACS,
    COORD_SYSTEM_MCS,
    COORD_SYSTEM_VALUES,
    COORD_TYPE_DIM,
    COORD_TYPE_XYZ,
    COORD_TYPE_XYZ_RX_RY_RZ,
    CMD_ACK,
    CMD_CLOSE,
    CMD_HOME,
    CMD_MOVE,
    CMD_PING,
    CMD_POWER_OFF,
    CMD_POWER_ON,
    CMD_READ_POS,
    FIXED_NOTE,
    FrameSplitter,
    MAX_PAYLOAD,
    POS_SCALE,
    SOF,
    STATUS_BAD_ARG,
    STATUS_MOTION_ERROR,
    STATUS_NOT_READY,
    STATUS_OK,
    STATUS_TEXT,
    STATUS_TIMEOUT,
    STATUS_UNKNOWN_CMD,
    build_frame,
    cmd_name,
    crc16_modbus,
    from_fixed,
    pack_coord,
    pack_home,
    pack_move,
    pack_positions,
    pack_read_pos,
    parse_frame,
    split_frame,
    status_text,
    to_fixed,
    unpack_ack,
    unpack_ack_pos,
    unpack_coord,
    unpack_positions,
    validate_coord,
)

# Shorthands: coordinate system (0=ACS, 1=MCS) and coordinate dimension (0=3D, 1=6D)
ACS = COORD_SYSTEM_ACS
MCS = COORD_SYSTEM_MCS
XYZ = COORD_TYPE_XYZ
XYZ_RX_RY_RZ = COORD_TYPE_XYZ_RX_RY_RZ

__version__ = "0.3.0"

__all__ = [
    # Client
    "RobonixClient",
    "Result",
    "PlcError",
    "PlcLinkError",
    "PlcTimeout",
    "DEFAULT_PORT",
    "format_position",
    "parse_position",
    # Transport error codes
    "TE_OK",
    "TE_LINK",
    "TE_SEND",
    "TE_TIMEOUT",
    "TE_BAD_REPLY",
    "TE_QUEUE_FULL",
    "TE_FORBIDDEN",
    "TE_BAD_ARG",
    "TE_TEXT",
    # Protocol
    "SOF",
    "MAX_PAYLOAD",
    "POS_SCALE",
    "FIXED_NOTE",
    "build_frame",
    "parse_frame",
    "split_frame",
    "FrameSplitter",
    "crc16_modbus",
    "cmd_name",
    "status_text",
    "pack_coord",
    "unpack_coord",
    "validate_coord",
    "to_fixed",
    "from_fixed",
    "pack_positions",
    "unpack_positions",
    "pack_move",
    "pack_read_pos",
    "pack_home",
    "unpack_ack",
    "unpack_ack_pos",
    # Command codes
    "CMD_PING",
    "CMD_POWER_ON",
    "CMD_POWER_OFF",
    "CMD_HOME",
    "CMD_MOVE",
    "CMD_READ_POS",
    "CMD_CLOSE",
    "CMD_ACK",
    # Coordinates
    "COORD_TYPE_XYZ",
    "COORD_TYPE_XYZ_RX_RY_RZ",
    "COORD_TYPE_DIM",
    "COORD_SYSTEM_ACS",
    "COORD_SYSTEM_MCS",
    "COORD_SYSTEM_VALUES",
    "ACS",
    "MCS",
    "XYZ",
    "XYZ_RX_RY_RZ",
    # Status
    "STATUS_OK",
    "STATUS_BAD_ARG",
    "STATUS_MOTION_ERROR",
    "STATUS_UNKNOWN_CMD",
    "STATUS_NOT_READY",
    "STATUS_TIMEOUT",
    "STATUS_TEXT",
    "__version__",
]

"""In-process bridge from the semantic layer to ``plc_sdk``.

Call chain:

    handler -> PlcBridge -> link.CassPlc -> link.TargetPool -> plc_sdk.RobonixClient -> socket

Each of the three layers handles one thing, with no overlap:

| Layer | Handles | Does not know |
|---|---|---|
| ``plc_sdk`` | byte layout, CRC, SEQ, payload encoding/decoding | connection management, business config |
| ``link`` | serialization, whitelist, cooldown, no reconnect after failure, timeout estimation | coordinate semantics |
| This module | adapts ``plc_sdk.Result`` to the shape the contract wants, converges error codes | protocol details |

Why the bridge layer exists (rather than letting main.py call link directly):
1. **Return type**: ``plc_sdk.Result.values`` is a tuple, while the contract has ``float64[] position``.
   Passed through as-is, not truncated: interpreting dimensions per ACS/MCS is the semantic layer's job.
2. **Error code convergence**: the contract promises 0..7 for ``transport_error`` externally, while the semantic layer also has locally
   ``TE_NOT_READY=11`` (service not up) and ``TE_LIMIT=12`` (outside workspace, no frame sent).
   8/9/10 are reserved and not reused, so old logs are not misread.
3. **Single-instance constraint**: the PLC is single-session by design; the whole process must have only one connection pool.
   The bridge object is that sole owner; ``build()`` should be called only once.
"""

from __future__ import annotations

import logging
from dataclasses import dataclass

from . import link
from .plc_sdk import protocol as proto
from .plc_sdk.client import (
    TE_BAD_ARG as _SDK_TE_BAD_ARG,
    TE_BAD_REPLY as _SDK_TE_BAD_REPLY,
    TE_FORBIDDEN as _SDK_TE_FORBIDDEN,
    TE_LINK as _SDK_TE_LINK,
    TE_OK as _SDK_TE_OK,
    TE_QUEUE_FULL as _SDK_TE_QUEUE_FULL,
    TE_SEND as _SDK_TE_SEND,
    TE_TIMEOUT as _SDK_TE_TIMEOUT,
)

log = logging.getLogger("hdu_cass_plc.plc")

# Transport error codes with the same meaning as plc_sdk / protocol. The semantic layer passes them through, no re-encoding.
# Names keep the semantic layer's naming (CONNECT / DENIED / BUSY); values come directly from plc_sdk,
# avoiding writing the numbers in two places (that kind of duplication drifts sooner or later).
TE_NONE = _SDK_TE_OK
TE_CONNECT = _SDK_TE_LINK
TE_SEND = _SDK_TE_SEND
TE_TIMEOUT = _SDK_TE_TIMEOUT
TE_BAD_REPLY = _SDK_TE_BAD_REPLY
TE_BUSY = _SDK_TE_QUEUE_FULL
TE_DENIED = _SDK_TE_FORBIDDEN
TE_BAD_ARG = _SDK_TE_BAD_ARG
# 8 / 9 / 10 are reserved and unassigned; do not reuse.

# Target outside this layer's workspace (the workspace section of `workcell.yaml`). **No frame sent**.
# Kept separate from TE_BAD_ARG because field interpretation is completely different: bad_arg is "argument shape is wrong",
# limit is "arguments are fine, but that position would collide". Merging them into one code would make logs unable to tell
# "did I get the units wrong".
TE_LIMIT = 12

# Codes produced by this layer itself: SDK not initialized properly (on_init failed or already shut down).
# Unrelated to the link - upper layers use this to distinguish "service not up" from "PLC unreachable".
TE_NOT_READY = 11

# These codes mean "the link itself is suspicious"; the inferred powered/homed values are no longer trusted.
LINK_LOST_CODES = frozenset(
    {TE_CONNECT, TE_SEND, TE_TIMEOUT, TE_BAD_REPLY, TE_NOT_READY}
)

# The semantic layer is fixed at 6 dimensions (XYZRxRyRz) - this is the **protocol wire width**, not the robot's joint count.
# Callers do not need to know "there are 3 more dimensions".
# The value must match firmware ARM1_tsCoordType, otherwise the PLC returns status=1(BAD_ARG).
CT_XYZ_RX_RY_RZ = int(link.COORD_TYPE)

# PLC reply status=0.
ST_OK = proto.STATUS_OK


@dataclass
class Outcome:
    """Result of one command; fields correspond one-to-one with the contract response."""

    transport_ok: bool = False
    transport_error: int = TE_NONE
    plc_status: int = -1          # set to -1 when transport_ok=False: the PLC never spoke
    plc_err: int = 0
    plc_busy: int = 0
    # Raw PLC position (wire dimension, measured 6). Truncation/interpretation is done by the semantic layer per coordinate system:
    # ACS takes the first config.dof, MCS takes 6. **No truncation here** - silently dropping
    # extra axes at the transport layer would decide for the caller "which axis is unimportant".
    position: tuple = ()

    @property
    def valid(self) -> bool:
        return self.transport_ok and self.plc_status == ST_OK


def _outcome(res) -> Outcome:
    """``link.Reply`` -> ``Outcome``. Position is passed through as-is; interpretation per coordinate system is left to the semantic layer."""
    return Outcome(
        transport_ok=res.transport_ok,
        transport_error=res.transport_error,
        plc_status=res.plc_status,
        plc_err=res.plc_err,
        plc_busy=res.plc_busy,
        position=tuple(res.values),
    )


class PlcBridge:
    """Translate contracts into SDK calls. Thread safety is handled by link's connection pool."""

    def __init__(self, plc: link.CassPlc):
        self._plc = plc

    def read_pos(self, host: str, port: int, coord_system: int) -> Outcome:
        return _outcome(self._plc.read_pos(host, port, coord_system))

    def move(self, host: str, port: int, coord_system: int, values) -> Outcome:
        return _outcome(self._plc.move(host, port, coord_system, values))

    def power_on(self, host: str, port: int) -> Outcome:
        return _outcome(self._plc.power_on(host, port))

    def power_off(self, host: str, port: int) -> Outcome:
        return _outcome(self._plc.power_off(host, port))

    def home(self, host: str, port: int) -> Outcome:
        return _outcome(self._plc.home(host, port))

    def stats(self) -> dict:
        return self._plc.stats()

    def targets(self) -> list:
        """Targets this process has connected to. Shutdown auto power-off sends one frame to each target."""
        return self._plc.targets()

    def close(self) -> None:
        self._plc.close()


def build(cfg, *, default_port: int, allowed_hosts) -> PlcBridge:
    """Build the bridge from the primitive config. Raises `ValueError` on invalid config (converted to Err by init).

    Target address / port / whitelist come from ``workcell.yaml``; ``cfg`` contains only transport tuning.
    Semantic fields (dof / supports_mcs / reject_zero_target) are interpreted by main.py,
    and are explicitly excluded here so they are not reported as unknown keys.
    """
    transport_keys = {
        k: v for k, v in (cfg or {}).items()
        if k not in link.NON_TRANSPORT_KEYS
    }
    plc = link.build(
        transport_keys, default_port=default_port, allowed_hosts=allowed_hosts,
    )
    return PlcBridge(plc)

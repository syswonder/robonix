"""RobonixClient - TCP session layer for the CASS PLC (synchronous frame-by-frame handshake).

Responsibility boundary: turn a command into a frame, send it, wait for the
ACK with the same SEQ, and return :class:`Result`. No kinematics, trajectories,
or business configuration.

Semantics (all from ``POUS/TcpServer.XML`` and on-site tests):

1. Roles: the PLC is the server (listens on 2000), this class is the client;
   the PLC is **single-session** and serves only one connection at a time.
2. Frame-by-frame sync: send one frame -> wait for the ACK with the same SEQ
   -> only then send the next frame. The ACK is sent **after** the action
   completes (MOVE waits for arrival, HOME for homing, POWER_* for enable
   completion), so timeouts must be estimated from the motion size, not a
   fixed value. The PLC does not read new frames during motion; a PING sent in
   the meantime gets no reply.
3. Exit must send CLOSE_SESSION(0x0A): in state 50 the firmware waits for the
   ACK's ``SendDone`` before entering state 90 and closing the connection. If
   the client closes as soon as it gets the ACK, the PLC loops between
   20<->60, showing as "connects but never replies" - only a power cycle
   recovers it. Therefore ``close()`` here always tries the handshake first.
4. **Do not reconnect after a timeout.** A timeout means the PLC did not read
   that frame (likely executing in state 40); the state machine is no longer
   flowing normally, and reconnecting only stuffs the backlog with zombie
   connections. On link failure, stop and wait for a reset.
5. Positions are **int32 (value ×1000)**, not IEEE754 double - based on
   firmware ``ARM1_tsTgt[i] := DINT_TO_REAL(...) / 1000.0`` and
   ``REAL_TO_DINT(pos * 1000.0)`` in the ACK.

Result structure
----------------
All commands return :class:`Result` without raising (except for a broken link
in ``close_session``; ``request`` also folds link/timeout into
``Result.transport_*``). The two dimensions must not be mixed:

    transport_ok=False   -> the command was not delivered (link / timeout / format)
    status != 0          -> the PLC received it but rejected it (bad argument / not ready / motion error ...)
"""

from __future__ import annotations

import logging
import math
import socket
import time
from collections.abc import Sequence
from dataclasses import dataclass

from . import protocol as proto

log = logging.getLogger(__name__)

DEFAULT_PORT = 2000
RECV_CHUNK = 4096

# Transport-layer error codes (same semantics as the protocol error codes, for unified log/alert reading)
TE_OK = 0
TE_LINK = 1
TE_SEND = 2
TE_TIMEOUT = 3
TE_BAD_REPLY = 4
TE_QUEUE_FULL = 5
TE_FORBIDDEN = 6
TE_BAD_ARG = 7

TE_TEXT = {
    TE_OK: "OK",
    TE_LINK: "link",
    TE_SEND: "send",
    TE_TIMEOUT: "timeout",
    TE_BAD_REPLY: "bad reply",
    TE_QUEUE_FULL: "busy",
    TE_FORBIDDEN: "whitelist",
    TE_BAD_ARG: "bad arg",
}

# Timeout baselines (seconds). Although the firmware has tsWaitPwr=20s /
# tsWaitMov=120s limits, the client budget should still be estimated by the
# caller from the motion size; these are only defaults.
TMO_PING = 3.0
TMO_POWER = 30.0        # firmware limit is 20 s; leave headroom
TMO_POS = 5.0
TMO_MOVE = 120.0
TMO_HOME = 120.0


class PlcError(Exception):
    """The PLC explicitly returned a non-zero status: command rejected, but the link is fine."""


class PlcTimeout(TimeoutError):
    """Timed out waiting for ACK. The connection state is now uncertain; drop the connection."""


class PlcLinkError(ConnectionError):
    """Link-layer error: cannot connect, closed by peer, or send failed."""


@dataclass
class Result:
    """Complete result of one command."""

    cmd: int = -1
    transport_ok: bool = False
    transport_error: int = TE_OK
    status: int = -1                 # set to -1 when transport_ok=False: the PLC said nothing
    err: int = 0
    busy: int = 0
    elapsed: float = 0.0
    values: tuple[float, ...] = ()
    raw: bytes = b""

    @property
    def ok(self) -> bool:
        """Link is up and the PLC returned OK."""
        return self.transport_ok and self.status == proto.STATUS_OK

    @property
    def valid(self) -> bool:
        """Whether position data is trustworthy (same as ok)."""
        return self.ok

    def line(self) -> str:
        name = proto.cmd_name(self.cmd) if self.cmd >= 0 else "-"
        if not self.transport_ok:
            return "[%s] FAIL  link failure: %s  %.2fs" % (
                name, TE_TEXT.get(self.transport_error, "?"), self.elapsed)
        s = "[%-8s] %-4s status=%d(%s)  err=%d  busy=%d  %.2fs" % (
            name,
            "OK" if self.ok else "FAIL",
            self.status,
            proto.status_text(self.status),
            self.err,
            self.busy,
            self.elapsed,
        )
        if self.values:
            s += "\n           " + format_position(self.values)
        return s

    __str__ = line


def format_position(values: Sequence[float]) -> str:
    """Format a position as ``X=.. Y=.. Z=.. RX=.. RY=.. RZ=..`` (mm / deg)."""
    names = ("X", "Y", "Z", "RX", "RY", "RZ")
    return "  ".join(
        "%s=%9.3f" % (names[i] if i < len(names) else "A%d" % i, v)
        for i, v in enumerate(values)
    )


def parse_position(text: str, dim: int = 6) -> tuple[float, ...]:
    """Parse ``"90 -90 0 0 90 0"`` or a comma-separated string into ``dim`` floats."""
    parts = text.replace(",", " ").split()
    if len(parts) != dim:
        raise ValueError("need %d numbers, got %d" % (dim, len(parts)))
    values = tuple(float(p) for p in parts)
    for v in values:
        if not math.isfinite(v):
            raise ValueError("coordinates contain a non-finite number: %r" % (v,))
    return values


class RobonixClient:
    """Synchronous request/reply connection to the PLC. Not thread-safe: use one instance from one thread at a time."""

    def __init__(
        self,
        host: str,
        port: int = DEFAULT_PORT,
        timeout: float = TMO_PING,
        connect_timeout: float = 3.0,
        coord_type: int = proto.COORD_TYPE_XYZ_RX_RY_RZ,
    ):
        self.host = host
        self.port = int(port) if port else DEFAULT_PORT
        self.timeout = float(timeout)
        self.connect_timeout = float(connect_timeout)
        # This device's ARM1_tsCoordType. READ_POS / MOVE TYPE must match it, otherwise the PLC returns status=1.
        self.coord_type = int(coord_type)
        proto.validate_coord(self.coord_type, proto.COORD_SYSTEM_ACS)
        self._sock: socket.socket | None = None
        self._splitter = proto.FrameSplitter()
        self._seq = 0
        # Whether the link from the previous command is no longer trustworthy (timeout / disconnect / bad frame).
        # Once set, request() returns TE_LINK directly and does not send frames on a dirty channel.
        self._broken = False
        self._broken_reason = ""

    # ------------------------------------------------------------------
    # Connection management
    # ------------------------------------------------------------------
    @property
    def connected(self) -> bool:
        return self._sock is not None

    def connect(self) -> None:
        """Establish the connection. Raises ``PlcLinkError`` on failure."""
        self.close()
        try:
            sock = socket.create_connection(
                (self.host, self.port), timeout=self.connect_timeout
            )
        except OSError as exc:
            raise PlcLinkError("failed to connect to %s:%d: %s" % (self.host, self.port, exc)) from exc
        sock.settimeout(self.timeout)
        try:
            sock.setsockopt(socket.IPPROTO_TCP, socket.TCP_NODELAY, 1)
        except OSError:
            pass
        self._sock = sock
        self._splitter.reset()
        self._seq = 0
        self._broken = False
        self._broken_reason = ""
        log.debug("connected to %s:%d", self.host, self.port)

    def close(self) -> None:
        """Close the socket directly (no handshake). Use ``close_session()`` for a normal exit."""
        if self._sock is not None:
            try:
                self._sock.close()
            except OSError:
                pass
        self._sock = None

    def __enter__(self) -> "RobonixClient":
        self.connect()
        return self

    def __exit__(self, *exc) -> None:
        self.close_session(quiet=True)
        self.close()

    def close_session(self, quiet: bool = False) -> bool:
        """Close the session with 0x0A; returns whether the PLC's ACK was received.

        Firmware: receive 0x0A -> state 50 sends ACK -> after ``SendDone`` enter
        state 90 ``Close FB`` (send FIN) -> state 0 -> 10 accept again. The
        client must at least wait for the ACK before closing the socket,
        otherwise the PLC's Close FB may still be running when the next Accept
        hits it and the state machine gets stuck at 20/30.
        """
        if self._sock is None:
            return False
        if self._broken:
            # A late ACK may still be lying on the channel; sending 0x0A will not drain it cleanly, so just close.
            log.info("channel is broken (%s), skipping 0x0A handshake", self._broken_reason)
            return False
        res = self.request(proto.CMD_CLOSE, timeout=TMO_PING)
        ok = res.transport_ok
        if not ok and not quiet:
            log.warning("CLOSE not acknowledged: %s", res.line())
        return ok

    def mark_broken(self, reason: str) -> None:
        self._broken = True
        self._broken_reason = reason

    # ------------------------------------------------------------------
    # Low-level I/O
    # ------------------------------------------------------------------
    def _next_seq(self) -> int:
        # The firmware does not validate SEQ, it just echoes it; cycling 0..255 is enough here.
        seq = self._seq
        self._seq = (self._seq + 1) & 0xFF
        return seq

    def _send(self, cmd: int, seq: int, payload: bytes) -> None:
        assert self._sock is not None
        frame = proto.build_frame(cmd, seq, payload)
        try:
            self._sock.sendall(frame)
        except OSError as exc:
            raise PlcLinkError("send failed: %s" % exc) from exc

    def _recv_until(self, seq: int, deadline: float) -> tuple[int, bytes]:
        """Read frames until the ACK for this SEQ arrives, returning ``(status, payload)``.

        Matches by seq only and does not check cmd (ACK is always 0x80). Frames
        for other SEQs (including late ACKs from a timed-out previous command)
        are discarded. Raises ``PlcTimeout`` past the deadline, and
        ``PlcLinkError`` if the peer closes or the socket errors.
        """
        if self._sock is None:
            raise PlcLinkError("not connected")
        while True:
            hit = self._take_ack(seq)
            if hit is not None:
                return hit

            remain = deadline - time.monotonic()
            if remain <= 0:
                raise PlcTimeout("timed out waiting for reply (%.1fs)" % (self.timeout,))
            try:
                self._sock.settimeout(remain)
                chunk = self._sock.recv(RECV_CHUNK)
            except socket.timeout:
                raise PlcTimeout("timed out waiting for reply") from None
            except OSError as exc:
                raise PlcLinkError("receive failed: %s" % exc) from exc
            if not chunk:
                raise PlcLinkError("peer closed the connection")
            self._splitter.feed(chunk)

    def _take_ack(self, seq: int) -> tuple[int, bytes] | None:
        """Find the ACK for this seq among the pending frames; discard all other frames.

        Late ACKs (from a previous timed-out command) and non-ACK frames must
        not be left for the next command.
        """
        hit: tuple[int, bytes] | None = None
        for raw in self._splitter.drain():
            parsed = proto.split_frame(raw)
            if parsed is None:
                continue
            cmd, fseq, payload = parsed
            if cmd == proto.CMD_ACK and fseq == seq and hit is None:
                status, _, _ = proto.unpack_ack(payload)
                hit = (status, payload)
        return hit

    # ------------------------------------------------------------------
    # Generic request
    # ------------------------------------------------------------------
    def request(
        self,
        cmd: int,
        payload: bytes = b"",
        timeout: float | None = None,
    ) -> Result:
        """Send one frame and wait for the completion ACK, returning :class:`Result` (never raises)."""
        if self._sock is None:
            return Result(cmd=cmd, transport_error=TE_LINK)
        if self._broken:
            log.warning("%s not sent: channel is broken (%s)", proto.cmd_name(cmd), self._broken_reason)
            return Result(cmd=cmd, transport_error=TE_LINK)

        budget = self.timeout if timeout is None else float(timeout)
        seq = self._next_seq()
        started = time.monotonic()
        try:
            self._send(cmd, seq, payload)
        except PlcLinkError as exc:
            log.warning("%s send failed: %s", proto.cmd_name(cmd), exc)
            self.mark_broken("send failed")
            return Result(cmd=cmd, transport_error=TE_SEND,
                          elapsed=time.monotonic() - started)

        try:
            status, ack_payload = self._recv_until(seq, started + budget)
        except PlcTimeout as exc:
            log.warning("%s timed out: %s", proto.cmd_name(cmd), exc)
            self.mark_broken("timeout")
            return Result(cmd=cmd, transport_error=TE_TIMEOUT,
                          elapsed=time.monotonic() - started)
        except PlcLinkError as exc:
            log.warning("%s link error: %s", proto.cmd_name(cmd), exc)
            self.mark_broken("link error")
            return Result(cmd=cmd, transport_error=TE_LINK,
                          elapsed=time.monotonic() - started)

        elapsed = time.monotonic() - started
        _, err, busy = proto.unpack_ack(ack_payload)
        return Result(
            cmd=cmd,
            transport_ok=True,
            status=status,
            err=err,
            busy=busy,
            elapsed=elapsed,
            raw=ack_payload,
        )

    # ------------------------------------------------------------------
    # Six commands
    # ------------------------------------------------------------------
    def ping(self, timeout: float | None = None) -> Result:
        return self.request(proto.CMD_PING, timeout=timeout or TMO_PING)

    def power_on(self, timeout: float | None = None) -> Result:
        """Power on / enable. The PLC sends the ACK after ARM1_powerDone; firmware limit is 20 s."""
        return self.request(proto.CMD_POWER_ON, timeout=timeout or TMO_POWER)

    def power_off(self, timeout: float | None = None) -> Result:
        return self.request(proto.CMD_POWER_OFF, timeout=timeout or TMO_POWER)

    def home(self, timeout: float | None = None) -> Result:
        """Home. The target is determined by the PLC-side ARM1_tsHomePos; no payload."""
        return self.request(proto.CMD_HOME, timeout=timeout or TMO_HOME)

    def move(
        self,
        position: Sequence[float],
        coord_system: int = proto.COORD_SYSTEM_MCS,
        timeout: float | None = None,
        coord_type: int | None = None,
    ) -> Result:
        """Move in the given coordinate system. ``position`` holds actual values (mm / deg)."""
        ctype = self.coord_type if coord_type is None else int(coord_type)
        try:
            payload = proto.pack_move(ctype, coord_system, position)
        except ValueError as exc:
            log.warning("move bad argument, no frame sent: %s", exc)
            return Result(cmd=proto.CMD_MOVE, transport_error=TE_BAD_ARG)
        return self.request(proto.CMD_MOVE, payload, timeout or TMO_MOVE)

    def move_to(self, position: Sequence[float], **kwargs) -> Result:
        """Alias for ``move``: full 6D pose."""
        return self.move(position, **kwargs)

    def read_pos(
        self,
        coord_system: int = proto.COORD_SYSTEM_MCS,
        timeout: float | None = None,
        coord_type: int | None = None,
    ) -> Result:
        """Read the actual position; placed in ``Result.values`` on success."""
        ctype = self.coord_type if coord_type is None else int(coord_type)
        try:
            payload = proto.pack_read_pos(ctype, coord_system)
            dim = proto.validate_coord(ctype, coord_system)
        except ValueError as exc:
            log.warning("read_pos bad argument, no frame sent: %s", exc)
            return Result(cmd=proto.CMD_READ_POS, transport_error=TE_BAD_ARG)
        res = self.request(proto.CMD_READ_POS, payload, timeout or TMO_POS)
        if res.ok and res.raw:
            try:
                res.values = proto.unpack_positions(res.raw, dim, offset=4)
            except ValueError as exc:
                log.warning("failed to parse READ_POS reply position: %s", exc)
                res.transport_ok = False
                res.transport_error = TE_BAD_REPLY
        return res

    # ------------------------------------------------------------------
    # Helpers
    # ------------------------------------------------------------------
    def estimate_move_timeout(
        self,
        base: Sequence[float] | None,
        target: Sequence[float],
        speed: float = 20.0,
        ceiling: float = TMO_MOVE,
    ) -> float:
        """Estimate the MOVE wait limit from linear speed.

        The protocol has no speed field and the ACK comes after arrival, so
        the only option is "distance / nominal speed". Without a position
        reference, return ceiling directly. This is a **safety upper bound**,
        not a control parameter.
        """
        if base is None or speed <= 0.0:
            return ceiling
        n = min(3, len(base), len(target))
        if n <= 0:
            return ceiling
        dist = math.dist(tuple(base[:n]), tuple(target[:n]))
        return min(ceiling, max(30.0, dist / speed * 3.0 + 15.0))

    def __repr__(self) -> str:
        state = "connected" if self.connected else "closed"
        if self._broken:
            state += ",broken"
        return "<RobonixClient %s:%d %s>" % (self.host, self.port, state)

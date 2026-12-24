"""PLC session management: serialized, whitelist, cooldown, no reconnect after loss.

**This module does not implement the protocol.** Byte layout, CRC, payload, and
framing all live in ``plc_sdk``, which is a standard component and is read-only.
This module only answers "when can we connect, and how do we queue once
connected" — this part is **deployment policy**, not protocol.

Why this layer exists (every point comes from ``plc_sdk/protocol.py`` and
bench testing)
-------------------------------------------------------
1. **Serialize per target**: the PLC is a single-connection server and only
   serves one command at a time. Concurrency must be queued in-process;
   opening multiple connections only crowds each other out. If the lock is
   not available, wait up to ``queue_timeout_s``; on timeout return
   ``TE_QUEUE_FULL(5)``.
2. **Whitelist before sending SYN**: targets not in ``allowed_hosts`` get
   ``TE_FORBIDDEN(6)`` and not a single byte is sent. AA55 has no session
   isolation; any device on the network segment that accepts this frame will
   be driven.
3. **Connect failures need a cooldown**: after a failure, no SYN is sent for
   ``connect_backoff_s``.
4. **No auto-reconnect after timeout/broken link**: a lost channel means the
   ACK for that command may still be sitting in the socket, and reconnecting
   only makes the state machine messier. At that point the target is marked
   poisoned, subsequent requests directly return ``TE_LINK(1)``, and the
   operator must power-cycle and restart the service.
   Auto-reconnect looks friendlier, but turns "must reset" into "flaky" —
   which is harder to debug.
   The only exception is ``reconnect_grace_s``: if PING does not answer right
   after connecting, the PLC is usually still recovering from the previous
   disconnect (about 8 s gap measured). Waiting a while and retrying once is
   an action within the same target, not a reconnect.
"""

from __future__ import annotations

import logging
import math
import threading
import time
from contextlib import contextmanager
from dataclasses import dataclass

from . import conventions as conv
from .plc_sdk.client import (
    TE_BAD_ARG,
    TE_FORBIDDEN,
    TE_LINK,
    TE_QUEUE_FULL,
    PlcLinkError,
    RobonixClient,
)

log = logging.getLogger("hdu_cass_plc.link")

# The PLC coordinate dimension is a **device property** (firmware
# ARM1_tsCoordType); this project is 6-dimensional. Sending 3 dimensions gets
# status=1(BAD_ARG) back, so it is fixed here and not exposed to callers.
# This is the **protocol wire width** (both ACS and MCS are received as 6
# dimensions), not "how many joints the body has" — the body's joint count is
# determined by manifest config.dof, see conventions.WIRE_DIM.
COORD_TYPE = 1

# These transport_error values mean the link itself is no longer trustworthy
# (send failed / ACK wait timed out / bad reply format / connect failed). Once
# one appears, mark the target poisoned: the PLC is single-session, and
# continuing to send frames on a dirty channel only makes the state machine
# harder to recover.
# 5 (busy), 6 (whitelist), 7 (arg) do not count — they mean the link is fine.
_CHANNEL_LOST = frozenset({1, 2, 3, 4})


@dataclass
class Reply:
    """Result of one command; fields correspond one-to-one with the contract reply.

    A successful ``Reply`` comes from ``plc_sdk.Result``; failures are
    constructed directly here, with ``plc_status`` always -1 (the PLC never
    spoke).
    """

    transport_ok: bool = False
    transport_error: int = 0
    plc_status: int = -1
    plc_err: int = 0
    plc_busy: int = 0
    values: tuple = ()
    elapsed: float = 0.0
    detail: str = ""

    @property
    def ok(self) -> bool:
        return self.transport_ok and self.plc_status == 0

    @classmethod
    def failure(cls, code: int, message: str = "", elapsed: float = 0.0):
        return cls(
            transport_ok=False, transport_error=code, plc_status=-1,
            elapsed=elapsed, detail=message,
        )

    @classmethod
    def from_client(cls, res) -> "Reply":
        """``plc_sdk.Result`` -> ``Reply``. Field renaming happens only here."""
        if not res.transport_ok:
            return cls(
                transport_ok=False,
                transport_error=res.transport_error,
                plc_status=-1,
                elapsed=res.elapsed,
            )
        return cls(
            transport_ok=True,
            transport_error=res.transport_error,
            plc_status=res.status,
            plc_err=res.err,
            plc_busy=res.busy,
            values=tuple(float(v) for v in res.values),
            elapsed=res.elapsed,
        )


class PoolError(Exception):
    """Session error carrying a transport error code. ``transport_error`` goes straight into the contract reply."""

    def __init__(self, transport_error: int, message: str):
        self.transport_error = int(transport_error)
        super().__init__(message)


class _Target:
    """Runtime state for one ``host:port``."""

    __slots__ = (
        "host", "port", "lock", "waiters", "client",
        "last_used", "backoff_until", "poisoned", "requests",
    )

    def __init__(self, host: str, port: int):
        self.host = host
        self.port = port
        self.lock = threading.Lock()      # serialized: PLC is single-session
        self.waiters = 0
        self.client: RobonixClient | None = None
        self.last_used = 0.0
        self.backoff_until = 0.0
        self.poisoned = ""                # non-empty = channel lost, no reconnect
        self.requests = 0

    @property
    def endpoint(self) -> str:
        return "%s:%d" % (self.host, self.port)


class TargetPool:
    """Manage sessions by ``(host, port)``. Thread-safe."""

    def __init__(
        self,
        *,
        allowed_hosts=(),
        connect_timeout: float = 3.0,
        io_timeout: float = 3.0,
        queue_timeout: float = 5.0,
        max_queue_depth: int = 8,
        idle_timeout: float = 0.0,
        connect_backoff: float = 5.0,
        reconnect_grace: float = 8.0,
    ):
        self._allowed = tuple(allowed_hosts or ())
        self._connect_timeout = float(connect_timeout)
        self._io_timeout = float(io_timeout)
        self._queue_timeout = float(queue_timeout)
        self._max_queue_depth = int(max_queue_depth)
        self._idle_timeout = float(idle_timeout)
        self._backoff = float(connect_backoff)
        self._grace = float(reconnect_grace)

        self._lock = threading.Lock()
        self._targets: dict = {}

    # ── target management ───────────────────────────────────────────────
    def _target_for(self, host: str, port: int) -> _Target:
        key = (host, port)
        with self._lock:
            target = self._targets.get(key)
            if target is None:
                target = _Target(host, port)
                self._targets[key] = target
            return target

    def _check_target(self, host: str, port: int) -> None:
        if not host or not (0 < port < 65536):
            raise PoolError(
                TE_BAD_ARG,
                "invalid target address: %r:%r (not given in request, not in workcell.yaml either)"
                % (host, port),
            )
        if self._allowed and host not in self._allowed:
            raise PoolError(
                TE_FORBIDDEN,
                "target %s is not in whitelist %s (tcp.allowed_hosts in workcell.yaml)"
                % (host, ", ".join(self._allowed)),
            )

    def _reserve(self, target: _Target) -> None:
        with self._lock:
            if target.waiters >= self._max_queue_depth:
                raise PoolError(
                    TE_QUEUE_FULL,
                    "%s already has %d requests queued (max_queue_depth=%d)"
                    % (target.endpoint, target.waiters, self._max_queue_depth),
                )
            target.waiters += 1

    def _unreserve(self, target: _Target) -> None:
        with self._lock:
            if target.waiters:
                target.waiters -= 1

    # ── connect / teardown ──────────────────────────────────────────────
    def _new_client(self, target: _Target) -> RobonixClient:
        return RobonixClient(
            target.host,
            target.port,
            timeout=self._io_timeout,
            connect_timeout=self._connect_timeout,
            coord_type=COORD_TYPE,
        )

    def _open(self, target: _Target) -> RobonixClient:
        """Connect and PING once. Raises :class:`PoolError` on failure."""
        try:
            cli = self._new_client(target)
            cli.connect()
        except (PlcLinkError, OSError) as exc:
            target.backoff_until = time.monotonic() + self._backoff
            raise PoolError(
                TE_LINK, "failed to connect to %s: %s" % (target.endpoint, exc)
            ) from exc

        if cli.ping(timeout=self._io_timeout).transport_ok:
            return cli

        # Connected but no ACK: the PLC is most likely still recovering from
        # the previous disconnect. This is the only allowed "wait and retry"
        # case, and it still holds this target's serial lock.
        cli.close()
        if self._grace > 0:
            log.warning(
                "%s connected but PING got no reply; waiting %.1fs then retrying once"
                " (the PLC has an ~8 s gap between disconnect and accepting again)",
                target.endpoint, self._grace,
            )
            time.sleep(self._grace)
            try:
                cli = self._new_client(target)
                cli.connect()
                if cli.ping(timeout=self._io_timeout).transport_ok:
                    return cli
                cli.close()
            except (PlcLinkError, OSError) as exc:
                target.backoff_until = time.monotonic() + self._backoff
                raise PoolError(
                    TE_LINK, "failed to connect to %s: %s" % (target.endpoint, exc)
                ) from exc

        target.backoff_until = time.monotonic() + self._backoff
        raise PoolError(
            TE_LINK,
            "%s connected but PING got no reply: the PLC may be stuck on an old session and needs a power-cycle"
            % target.endpoint,
        )

    def _close_target(self, target: _Target, reason: str = "") -> None:
        cli, target.client = target.client, None
        if cli is None:
            return
        if reason:
            log.info("%s closing session: %s", target.endpoint, reason)
        try:
            # Must go through the 0x0A handshake; a bare socket close leaves
            # the PLC stuck on an old session.
            cli.close_session(quiet=True)
        except Exception:  # noqa: BLE001  the close path must not raise
            pass
        try:
            cli.close()
        except Exception:  # noqa: BLE001
            pass

    def poison(self, host: str, port: int, reason: str) -> None:
        """Mark the target as "channel lost"; no auto-reconnect afterwards.

        Triggered only by users of :meth:`session` based on
        ``Result.transport_error``: the public API of ``plc_sdk`` already
        encodes this dimension in ``transport_error``, so there is no need to
        read its private fields.

        Also closes the old session (non-blocking: if the lock cannot be
        acquired, a request is in flight and the lock holder will itself see
        poisoned after returning). This way ``stats()`` no longer shows
        connected for a lost channel.
        """
        target = self._target_for(host, port)
        if not target.poisoned:
            target.poisoned = reason
            log.warning(
                "%s channel lost (%s): by protocol no auto-reconnect; power-cycle the PLC and restart the service",
                target.endpoint, reason,
            )
        if target.lock.acquire(blocking=False):
            try:
                self._close_target(target, reason="channel lost")
            finally:
                target.lock.release()
        # Otherwise a request is in flight: the lock holder exits session()
        # after returning, and the next _ensure_connected rejects directly
        # based on poisoned; target.client still points to the lost client,
        # but neither targets() nor stats() treats it as a usable connection.

    def _ensure_connected(self, target: _Target) -> None:
        if target.poisoned:
            raise PoolError(
                TE_LINK,
                "%s channel lost (%s): by protocol no auto-reconnect; power-cycle the PLC and restart the service"
                % (target.endpoint, target.poisoned),
            )

        cli = target.client
        if cli is not None:
            if cli.connected:
                if (
                    self._idle_timeout > 0
                    and time.monotonic() - target.last_used > self._idle_timeout
                ):
                    self._close_target(target, reason="idle timeout")
                else:
                    return
            else:
                self._close_target(target)

        now = time.monotonic()
        if now < target.backoff_until:
            raise PoolError(
                TE_LINK,
                "%s in connect cooldown, %.1fs remaining (connect_backoff_s)"
                % (target.endpoint, target.backoff_until - now),
            )

        target.client = self._open(target)

    # ── public entry points ─────────────────────────────────────────────
    @contextmanager
    def session(self, host: str, port: int):
        """Borrow a connected session that passed PING; returned on exit (sessions stay resident)."""
        host = (host or "").strip()
        port = int(port or 0)
        self._check_target(host, port)
        target = self._target_for(host, port)

        self._reserve(target)
        acquired = False
        try:
            if not target.lock.acquire(timeout=self._queue_timeout):
                raise PoolError(
                    TE_QUEUE_FULL,
                    "%s queue timeout (%.1fs): the PLC is single-session and can only serve one command at a time"
                    % (target.endpoint, self._queue_timeout),
                )
            acquired = True
            # Someone else may have marked it lost while we were queued; check again.
            self._ensure_connected(target)
            target.requests += 1
            try:
                yield target.client
            finally:
                target.last_used = time.monotonic()
        finally:
            if acquired:
                target.lock.release()
            self._unreserve(target)

    # ── diagnostics ─────────────────────────────────────────────────────
    def targets(self) -> list:
        """Targets ``(host, port)`` that are **actually connected** right now with the channel not lost.

        Shutdown power-off sends frames to each of these. Deliberately excludes
        two kinds of targets:
        - never connected (``client is None``): creating a new connection for
          power-off would only hang in the handshake timeout when the PLC is
          already powered off or stuck on an old session, stalling shutdown;
        - already poisoned: late frames on the channel are not drained yet,
          ``session()`` also rejects directly, and sending POWER_OFF cannot
          get a trustworthy confirmation.
        """
        with self._lock:
            targets = list(self._targets.values())
        return [
            (t.host, t.port) for t in targets
            if t.client is not None and t.client.connected and not t.poisoned
        ]

    def stats(self) -> dict:
        with self._lock:
            targets = list(self._targets.values())
        out = {}
        for t in targets:
            cli = t.client
            out[t.endpoint] = {
                "connected": bool(cli is not None and cli.connected),
                "requests": t.requests,
                "waiters": t.waiters,
                "poisoned": t.poisoned,
            }
        return out

    def close(self) -> None:
        """Close all sessions. Only in the order 0x0A -> ACK -> FIN will the PLC listen again.

        Fallback: if a target's serial lock cannot be acquired within 2 s
        (a request stuck in I/O), just close the socket bare, without waiting
        or handshake — the close path must not be blocked by an in-flight
        command.
        """
        with self._lock:
            targets = list(self._targets.values())
            self._targets.clear()
        for t in targets:
            # If someone is using it, wait until done; otherwise close the
            # socket bare so shutdown does not hang.
            if t.lock.acquire(timeout=2.0):
                try:
                    self._close_target(t, reason="close")
                finally:
                    t.lock.release()
            else:
                cli, t.client = t.client, None
                if cli is not None:
                    try:
                        cli.close()
                    except Exception:  # noqa: BLE001
                        pass


# ── transport config ────────────────────────────────────────────────────────
# Transport fields allowed in manifest config: and their defaults. **Keys not
# in the table are rejected**: a typo'd key being silently ignored lets "I
# thought I configured it" go all the way to the field.
TRANSPORT_DEFAULTS = {
    "connect_timeout_s": 3.0,
    "io_timeout_s": 3.0,
    "power_timeout_s": 25.0,          # firmware limit is 20 s; leave margin
    "queue_timeout_s": 5.0,
    "max_queue_depth": 8,
    "idle_timeout_s": 0.0,            # 0 = resident (recommended: one less chance lost per disconnect)
    "move_speed_mm_s": 200.0,         # only used to estimate ACK timeout for MCS targets
    # No longer used in estimation: ACS no longer estimates timeout from angle
    # (uses unknown_move_timeout_s); this key remains only for old manifest
    # compatibility: writing it is not an error and it takes no part in any
    # calculation.
    "move_speed_deg_s": 90.0,
    "home_timeout_s": 120.0,
    "unknown_move_timeout_s": 120.0,  # matches firmware ARM1_tsWaitMov
    "connect_backoff_s": 5.0,
    "reconnect_grace_s": 8.0,
}

_FLOAT_KEYS = tuple(
    k for k in TRANSPORT_DEFAULTS
    if k not in ("max_queue_depth",)
)

# Keys provided by workcell.yaml and not configured here. Passed in, they are
# silently ignored (not an error): target address, port, and whitelist are
# deployment facts passed separately by the caller.
_IGNORED_KEYS = (
    "allowed_hosts", "default_port", "port", "host",
    "workcell_file", "config_file",
)

# Semantic fields in manifest config: interpreted by main.py, not part of the
# transport layer.
SEMANTIC_KEYS = (
    "dof", "supports_mcs", "reject_zero_target", "shutdown_power_off",
)

# All keys in manifest config: interpreted by main.py and not part of the
# transport layer.
NON_TRANSPORT_KEYS = frozenset(SEMANTIC_KEYS) | frozenset(_IGNORED_KEYS)


def transport_config(cfg: dict, *, ignored=()) -> dict:
    """Validate and normalize transport parameters. Raises ``ValueError`` on invalid values (turned into Err by INIT).

    ``ignored`` are keys "the caller's business, not this module's" (e.g. the
    semantic field dof): they are skipped rather than rejected. Target address
    / port / whitelist are never read here — they come from ``workcell.yaml``
    and are passed separately by the caller, avoiding each side specifying
    half.

    Any key not in the table raises an error: silently ignoring a typo'd key
    is the worst kind of silent failure.
    """
    if not isinstance(cfg, dict):
        raise ValueError("config must be a mapping, got %r" % (type(cfg).__name__,))

    passthrough = set(_IGNORED_KEYS) | set(ignored)
    keys = set(cfg) - passthrough
    unknown = sorted(keys - set(TRANSPORT_DEFAULTS))
    if unknown:
        raise ValueError(
            "unknown key(s) in transport config: %s (allowed: %s)"
            % (", ".join(unknown), ", ".join(sorted(TRANSPORT_DEFAULTS)))
        )

    out = {}
    for key in _FLOAT_KEYS:
        raw = cfg.get(key, TRANSPORT_DEFAULTS[key])
        try:
            val = float(raw)
        except (TypeError, ValueError):
            raise ValueError("%s must be a number, got %r" % (key, raw)) from None
        if not math.isfinite(val) or val < 0:
            raise ValueError("%s must be a non-negative finite number, got %r" % (key, raw))
        out[key] = val

    try:
        depth = int(cfg.get("max_queue_depth", TRANSPORT_DEFAULTS["max_queue_depth"]))
    except (TypeError, ValueError):
        raise ValueError("max_queue_depth must be an integer") from None
    if depth < 1:
        raise ValueError("max_queue_depth must be >= 1, got %d" % depth)
    out["max_queue_depth"] = depth

    if out["power_timeout_s"] < out["io_timeout_s"]:
        raise ValueError(
            "power_timeout_s(%.1f) is less than io_timeout_s(%.1f): POWER_ON waits for the PLC "
            "to finish internally; using a normal round-trip timeout will certainly misjudge"
            % (out["power_timeout_s"], out["io_timeout_s"])
        )
    if out["home_timeout_s"] <= 0 or out["home_timeout_s"] < out["io_timeout_s"]:
        raise ValueError(
            "home_timeout_s(%.1f) must be positive and not less than io_timeout_s(%.1f)"
            % (out["home_timeout_s"], out["io_timeout_s"])
        )
    return out


# ── facade ──────────────────────────────────────────────────────────────────
class CassPlc:
    """Command facade. Calls only the public API of ``plc_sdk`` and does not modify it.

    Provides read_pos / move / home / power_on / power_off.
    """

    def __init__(self, *, default_port: int, allowed_hosts=(), **transport):
        self.default_port = int(default_port)
        self.allowed_hosts = tuple(allowed_hosts or ())
        self.io_timeout_s = float(transport.get("io_timeout_s", 3.0))
        self.power_timeout_s = float(transport.get("power_timeout_s", 25.0))
        self.move_speed_mm_s = float(transport.get("move_speed_mm_s", 200.0))
        self.home_timeout_s = float(transport.get("home_timeout_s", 120.0))
        self.unknown_move_timeout_s = float(
            transport.get("unknown_move_timeout_s", 120.0)
        )

        self._pool = TargetPool(
            allowed_hosts=self.allowed_hosts,
            connect_timeout=transport.get("connect_timeout_s", 3.0),
            io_timeout=self.io_timeout_s,
            queue_timeout=transport.get("queue_timeout_s", 5.0),
            max_queue_depth=transport.get("max_queue_depth", 8),
            idle_timeout=transport.get("idle_timeout_s", 0.0),
            connect_backoff=transport.get("connect_backoff_s", 5.0),
            reconnect_grace=transport.get("reconnect_grace_s", 8.0),
        )
        # Latest **MCS** position read per target: used only to estimate the
        # wait limit for MCS MOVE.
        # ACS (joint angles) is not stored here — angles and millimeters are
        # not comparable; mixing them only yields meaningless timeouts.
        self._last_pos: dict = {}

    @classmethod
    def from_mapping(cls, cfg: dict, *, default_port: int, allowed_hosts=()) -> "CassPlc":
        """Build an instance from manifest config:.

        Target address / port / whitelist come from ``workcell.yaml`` (passed
        by the caller); ``cfg`` only recognizes transport tuning, and the rest
        of the keys are judged by ``transport_config`` (unknown keys raise,
        semantic fields are explicitly excluded by the caller via ``ignored``).
        """
        return cls(
            default_port=default_port,
            allowed_hosts=allowed_hosts,
            **transport_config(cfg or {}),
        )

    # ── internals ───────────────────────────────────────────────────────
    def _endpoint(self, host: str, port: int) -> tuple:
        return (host or "").strip(), int(port or 0) or self.default_port

    def _move_timeout(self, host: str, port: int, coord_system: int, target) -> float:
        """Estimate the wait limit for MOVE from distance. The protocol has no speed field; ACK comes only after arrival.

        Estimate only for MCS: MCS distance is in millimeters and has an
        explicit ``move_speed_mm_s``. ACS is joint angles; each joint has a
        different angular speed (``move_speed_deg_s`` is only a rough
        average), so the timeout estimated from it is meaningless and may
        falsely time out on slow joints. ACS uses the firmware limit directly.
        """
        if int(coord_system) != int(conv.MCS):
            return self.unknown_move_timeout_s
        speed = self.move_speed_mm_s
        base = self._last_pos.get((host, port))
        if base is None or speed <= 0:
            return self.unknown_move_timeout_s
        try:
            dist = math.dist(tuple(base[:3]), tuple(target[:3]))
        except (TypeError, ValueError):
            return self.unknown_move_timeout_s
        # x3 + 15 s: excludes acceleration/deceleration, and ACK is sent only after the motion completes.
        return max(30.0, min(self.unknown_move_timeout_s, dist / speed * 3.0 + 15.0))

    def _run(self, host: str, port: int, fn) -> Reply:
        """Borrow a session and execute ``fn(client)``; pool errors become ``Reply``.

        ``plc_sdk`` uses ``transport_error`` to express "link / timeout / bad
        frame"; once such a code appears the channel is no longer trustworthy:
        this layer marks it poisoned and no longer auto-reconnects.
        """
        try:
            with self._pool.session(host, port) as cli:
                reply = Reply.from_client(fn(cli))
        except PoolError as exc:
            log.warning("%s:%s %s", host, port, exc)
            return Reply.failure(exc.transport_error, str(exc))
        except ValueError as exc:
            # plc_sdk's pack_* returns TE_BAD_ARG itself for invalid args;
            # reaching here means something else raised (e.g. a non-finite number).
            log.warning("%s:%s %s", host, port, exc)
            return Reply.failure(TE_BAD_ARG, str(exc))

        if reply.transport_error in _CHANNEL_LOST:
            self._pool.poison(host, port, "transport_error=%d" % reply.transport_error)
        return reply

    # ── commands ────────────────────────────────────────────────────────
    def read_pos(self, host, port, coord_system):
        host, port = self._endpoint(host, port)

        def run(cli):
            res = cli.read_pos(coord_system=int(coord_system), coord_type=COORD_TYPE)
            # Cache only MCS readings: only they mean "millimeter distance",
            # for estimating MOVE timeout.
            # ACS is joint angles; mixing it in would make the next MCS
            # estimate treat angles as millimeters.
            if res.ok and int(coord_system) == int(conv.MCS):
                self._last_pos[(host, port)] = tuple(res.values)
            return res

        return self._run(host, port, run)

    def move(self, host, port, coord_system, values):
        host, port = self._endpoint(host, port)
        target = tuple(float(v) for v in values)
        timeout = self._move_timeout(host, port, coord_system, target)

        def run(cli):
            res = cli.move(
                target, coord_system=int(coord_system), timeout=timeout,
                coord_type=COORD_TYPE,
            )
            if res.ok:
                if int(coord_system) == int(conv.MCS):
                    self._last_pos[(host, port)] = target
                else:
                    # ACS motion invalidates the previously cached MCS
                    # position. Keeping it would make the next MCS timeout
                    # estimate compute distance from a stale baseline —
                    # underestimating means an early ACK timeout, and an ACK
                    # timeout marks the target poisoned.
                    self._last_pos.pop((host, port), None)
            return res

        return self._run(host, port, run)

    def power_on(self, host, port):
        host, port = self._endpoint(host, port)
        return self._run(
            host, port, lambda cli: cli.power_on(timeout=self.power_timeout_s)
        )

    def power_off(self, host, port):
        host, port = self._endpoint(host, port)
        return self._run(
            host, port, lambda cli: cli.power_off(timeout=self.power_timeout_s)
        )

    def home(self, host, port):
        host, port = self._endpoint(host, port)
        def run(cli):
            # HOME may change position even if the PLC reports a motion error.
            self._last_pos.pop((host, port), None)
            return cli.home(timeout=self.home_timeout_s)
        return self._run(host, port, run)

    # ── diagnostics ─────────────────────────────────────────────────────
    def stats(self) -> dict:
        return self._pool.stats()

    def targets(self) -> list:
        """Targets ``(host, port)`` this process has connected to. Shutdown power-off sends frames to each of these."""
        return self._pool.targets()

    def close(self) -> None:
        """Release all sessions. Must complete the 0x0A handshake; a bare disconnect leaves the PLC stuck on an old session."""
        self._pool.close()

    def __repr__(self) -> str:
        return "<CassPlc port=%d allowed_hosts=%r>" % (
            self.default_port, self.allowed_hosts,
        )


def build(cfg, *, default_port: int, allowed_hosts) -> CassPlc:
    """Build the facade from primitive config. Raises `ValueError` on invalid config (turned into Err by init).

    Target address / port / whitelist come from ``workcell.yaml``; ``cfg``
    only recognizes transport tuning; semantic fields (dof etc.) and
    deployment fields are excluded by the caller before being passed in.
    """
    plc = CassPlc.from_mapping(
        cfg, default_port=default_port, allowed_hosts=allowed_hosts,
    )
    log.info("cass_plc ready: %r", plc)
    return plc

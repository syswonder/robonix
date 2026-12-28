# SPDX-License-Identifier: MIT
"""Atlas discovery + gRPC calls to the hdu_cass_plc primitive.

The skill never touches PLC sockets. It resolves the two moving primitive
contracts through Atlas, then calls the generated gRPC stubs:

    robonix/primitive/hdu_cass_plc/move
    robonix/primitive/hdu_cass_plc/home

The mirrored contract files under ``capabilities/primitive/hdu_cass_plc``
exist only so codegen emits these stubs. They are not declared as provided
capabilities.

Motion is point-by-point: ``hdu_cass_plc`` has no trajectory contract, so
``run_trajectory`` loops over the planned (x, y, z) waypoints and sends one
MCS ``move`` per point. Each ``move`` blocks until the PLC acknowledges
arrival. On any failed point the loop stops and never retries: the protocol
has no STOP, and retrying could duplicate a pen-down stroke.

Geometry (drawable area + pen heights) is no longer a primitive contract;
the skill reads it from the deployment repository's ``config/plotter.yaml``
on activation (see ``geometry.plotter_config``). The primitive's MCP tools
(``power_on`` / ``power_off`` / ``move`` / ``home`` / ``get_state``) remain
owned by the primitive and are never called by this skill for setup.
"""
from __future__ import annotations

import importlib
import threading
import time
from dataclasses import dataclass
from functools import lru_cache

import grpc

from robonix_api import ATLAS
from robonix_api.atlas_types import GrpcParams, Transport

from .geometry import plotter_config

REQUIRED_CONTRACTS = {
    "move": "robonix/primitive/hdu_cass_plc/move",
    "home": "robonix/primitive/hdu_cass_plc/home",
}

# MCS coordinate system id in hdu_cass_plc (1 = x,y,z mm + rx,ry,rz deg).
_COORD_MCS = 1


class PrimitiveDiscoveryError(RuntimeError):
    """One or more primitive contracts were not available in Atlas."""


class PrimitiveCallError(RuntimeError):
    """A primitive gRPC call failed (unreachable, timeout, upstream error)."""


@dataclass(frozen=True)
class Binding:
    endpoint: str
    service_name: str
    method: str


@dataclass(frozen=True)
class Geometry:
    """Machine geometry read from config/plotter.yaml."""

    x_min: float
    x_max: float
    y_min: float
    y_max: float
    z_up: float
    z_down: float


@dataclass(frozen=True)
class HomeResult:
    """Normalised result of the primitive ``home`` call."""

    success: bool
    message: str = ""
    elapsed_s: float = 0.0


@dataclass(frozen=True)
class TrajectoryResult:
    """Normalised result of the point-by-point trajectory loop."""

    success: bool
    message: str = ""
    points_accepted: int = 0
    points_completed: int = 0
    elapsed_s: float = 0.0


@lru_cache(maxsize=None)
def _generated_module(names: tuple[str, ...]):
    errors: list[str] = []
    for name in names:
        try:
            return importlib.import_module(name)
        except ImportError as exc:
            errors.append(f"{name}: {exc}")
    raise RuntimeError(
        "generated gRPC code not found (run scripts/build.sh): " + "; ".join(errors)
    )


def _pb2():
    return _generated_module(("hdu_cass_plc_pb2", "robonix_contracts_pb2"))


def _pb2_grpc():
    return _generated_module(("robonix_contracts_pb2_grpc", "hdu_cass_plc_pb2_grpc"))


def _binding(channel, contract_id: str) -> Binding:
    params = getattr(channel, "params", None)
    if not isinstance(params, GrpcParams) or not params.service_name or not params.method:
        raise PrimitiveDiscoveryError(
            f"Atlas returned no gRPC binding metadata for {contract_id}"
        )
    return Binding(
        endpoint=str(channel.endpoint),
        service_name=params.service_name,
        method=params.method,
    )


def _stub_name(service_name: str) -> str:
    """Map Atlas's fully-qualified gRPC service name to its Python stub class.

    Atlas returns ``robonix.contracts.<Service>``; generated Python classes
    drop the proto package prefix, so only the last name segment is used.
    """
    return f"{service_name.rsplit('.', 1)[-1]}Stub"


def _rpc_name(method_path: str) -> str:
    """Map Atlas's full gRPC method path to the stub's attribute name.

    Atlas returns ``/robonix.contracts.<Service>/<Method>``; generated Python
    stubs expose the RPC as an attribute named only ``<Method>``.
    """
    return method_path.rsplit("/", 1)[-1]


def resolve_endpoints(
    skill,
    *,
    timeout_s: float = 0.0,
    poll_s: float = 1.0,
) -> dict[str, Binding]:
    """Resolve all required primitive contracts, polling until timeout.

    ``timeout_s <= 0`` makes a single attempt. ``skill`` is the Robonix
    ``Skill`` instance; Atlas owns channel bookkeeping, so only the
    endpoint and gRPC binding metadata are retained.
    """
    budget = max(0.0, float(timeout_s))
    deadline = time.monotonic() + budget
    resolved: dict[str, Binding] = {}
    last_errors: dict[str, str] = {}

    while True:
        for key, contract_id in REQUIRED_CONTRACTS.items():
            if key in resolved:
                continue
            try:
                capability = ATLAS.find_unique_capability(
                    contract_id=contract_id,
                    transport=Transport.GRPC,
                )
                channel = skill.connect_capability(
                    capability, contract_id, Transport.GRPC
                )
                resolved[key] = _binding(channel, contract_id)
                last_errors.pop(key, None)
            except Exception as exc:  # noqa: BLE001 - retry until deadline
                last_errors[key] = str(exc)

        missing = [key for key in REQUIRED_CONTRACTS if key not in resolved]
        if not missing:
            return resolved

        remaining = deadline - time.monotonic()
        if remaining <= 0.0:
            detail = "; ".join(
                f"{REQUIRED_CONTRACTS[key]}: {last_errors.get(key, 'not found')}"
                for key in missing
            )
            raise PrimitiveDiscoveryError(
                f"hdu_cass_plc primitive contracts not available: {detail}"
            )
        time.sleep(min(max(0.05, poll_s), remaining))


def _describe_failure(label: str, response) -> str:
    """One-line failure description mirrored from the primitive response."""
    te = getattr(response, "transport_error", 0)
    status = getattr(response, "plc_status", -1)
    err = getattr(response, "plc_err", 0)
    detail = getattr(response, "limit_detail", "") or ""
    parts = [f"{label} failed: transport_error={te}, plc_status={status}, plc_err={err}"]
    if detail:
        parts.append(detail)
    return "; ".join(parts)


def _is_ok(response) -> bool:
    return bool(getattr(response, "transport_ok", False)) and int(
        getattr(response, "plc_status", -1)
    ) == 0


class PrimitiveClient:
    """Cached gRPC stubs for one set of resolved bindings."""

    def __init__(
        self, bindings: dict[str, Binding], *, default_timeout_s: float = 600.0
    ):
        missing = [key for key in REQUIRED_CONTRACTS if key not in bindings]
        if missing:
            raise ValueError(f"missing primitive bindings: {missing}")
        self._bindings = dict(bindings)
        self._default_timeout = float(default_timeout_s)
        self._lock = threading.Lock()
        self._channels: dict[str, object] = {}
        self._rpcs: dict[str, object] = {}

    def _rpc(self, key: str):
        with self._lock:
            rpc = self._rpcs.get(key)
            if rpc is not None:
                return rpc

            binding = self._bindings[key]
            channel = self._channels.get(binding.endpoint)
            if channel is None:
                channel = grpc.insecure_channel(
                    binding.endpoint, options=[("grpc.enable_http_proxy", 0)]
                )
                self._channels[binding.endpoint] = channel

            module = _pb2_grpc()
            stub_name = _stub_name(binding.service_name)
            stub_class = getattr(module, stub_name, None)
            if stub_class is None:
                available = sorted(
                    name for name in vars(module) if name.endswith("Stub")
                )
                raise PrimitiveCallError(
                    f"generated stub {stub_name!r} not found; available: {available}"
                )
            rpc_name = _rpc_name(binding.method)
            rpc = getattr(stub_class(channel), rpc_name, None)
            if rpc is None:
                raise PrimitiveCallError(
                    f"generated stub {stub_name!r} has no RPC {binding.method!r} "
                    f"(attribute {rpc_name!r})"
                )
            self._rpcs[key] = rpc
            return rpc

    def _timeout(self, timeout_s: float | None) -> float:
        if timeout_s is None:
            return self._default_timeout
        value = float(timeout_s)
        return value if value > 0.0 else self._default_timeout

    def move(self, x: float, y: float, z: float, *, timeout_s: float | None = None):
        """Move to one MCS point ``(x, y, z)`` in millimetres.

        ``target_host`` / ``target_port`` stay empty so the primitive uses
        the PLC target configured in ``config/workcell.yaml``.
        """
        pb2 = _pb2()
        request = pb2.Move_Request(
            coord_system=_COORD_MCS,
            position=[float(x), float(y), float(z)],
        )
        try:
            return self._rpc("move")(request, timeout=self._timeout(timeout_s))
        except grpc.RpcError as exc:
            raise PrimitiveCallError(
                f"move call failed: {_rpc_error(exc)}"
            ) from exc

    def run_trajectory(self, waypoints, *, timeout_s: float | None = None):
        """Execute ``(x, y, z)`` waypoints as one ``move`` per point.

        Returns a :class:`TrajectoryResult`. A failed point stops the loop
        immediately; the pen stays where it stopped and nothing is retried.
        """
        started = time.monotonic()
        points = list(waypoints)
        accepted = len(points)
        completed = 0
        for index, waypoint in enumerate(points, 1):
            try:
                response = self.move(
                    float(waypoint.x),
                    float(waypoint.y),
                    float(waypoint.z),
                    timeout_s=timeout_s,
                )
            except PrimitiveCallError as exc:
                return TrajectoryResult(
                    success=False,
                    message=(
                        f"move failed at waypoint {index}/{accepted}: {exc}"
                    ),
                    points_accepted=accepted,
                    points_completed=completed,
                    elapsed_s=time.monotonic() - started,
                )
            if not _is_ok(response):
                return TrajectoryResult(
                    success=False,
                    message=(
                        f"{_describe_failure(f'move (waypoint {index}/{accepted})', response)}"
                    ),
                    points_accepted=accepted,
                    points_completed=completed,
                    elapsed_s=time.monotonic() - started,
                )
            completed += 1
        return TrajectoryResult(
            success=True,
            message=f"moved {completed} waypoints",
            points_accepted=accepted,
            points_completed=completed,
            elapsed_s=time.monotonic() - started,
        )

    def home(self, *, timeout_s: float | None = None) -> HomeResult:
        pb2 = _pb2()
        try:
            response = self._rpc("home")(
                pb2.Home_Request(), timeout=self._timeout(timeout_s)
            )
        except grpc.RpcError as exc:
            raise PrimitiveCallError(f"home call failed: {_rpc_error(exc)}") from exc
        if not _is_ok(response):
            return HomeResult(
                success=False,
                message=_describe_failure("home", response),
                elapsed_s=float(getattr(response, "elapsed_s", 0.0)),
            )
        return HomeResult(
            success=True,
            message="homed",
            elapsed_s=float(getattr(response, "elapsed_s", 0.0)),
        )

    def get_geometry(self, *, timeout_s: float | None = None) -> Geometry:
        """Read the machine geometry: drawable area + pen heights.

        Static configuration from the deployment repository's
        ``config/plotter.yaml`` (the new primitive has no geometry contract).
        ``timeout_s`` is accepted for call-site compatibility and ignored.
        """
        try:
            geo, _ = plotter_config.load()
        except plotter_config.PlotterConfigError as exc:
            raise PrimitiveCallError(str(exc)) from exc
        return Geometry(
            x_min=geo.x_min,
            x_max=geo.x_max,
            y_min=geo.y_min,
            y_max=geo.y_max,
            z_up=geo.z_up,
            z_down=geo.z_down,
        )

    def close(self) -> None:
        with self._lock:
            for channel in self._channels.values():
                try:
                    channel.close()
                except Exception:  # noqa: BLE001 - teardown must not raise
                    pass
            self._channels.clear()
            self._rpcs.clear()


def _rpc_error(exc: grpc.RpcError) -> str:
    try:
        code = exc.code().name
        details = exc.details() or ""
    except Exception:  # noqa: BLE001 - some RpcError implementations are bare
        return str(exc)
    return f"{code}: {details}" if details else code

# SPDX-License-Identifier: MIT
"""Primitive client tests: Atlas stub mapping and point-by-point move loop."""

from __future__ import annotations

from types import SimpleNamespace
from unittest.mock import Mock

from plot.primitive_client import (  # noqa: F401
    Binding,
    PrimitiveCallError,
    PrimitiveClient,
    _rpc_name,
    _stub_name,
)
from plot.primitive_client import TrajectoryResult  # noqa: F401


def test_fully_qualified_service_name_drops_proto_package_prefix():
    # Atlas reports robonix.contracts.<Service>; the generated class is
    # <Service>Stub because grpc_tools names classes without the package.
    assert (
        _stub_name("robonix.contracts.RobonixPrimitiveHduCassPlcMove")
        == "RobonixPrimitiveHduCassPlcMoveStub"
    )


def test_unqualified_service_name_is_unchanged():
    assert _stub_name("RobonixPrimitiveHduCassPlcHome") == (
        "RobonixPrimitiveHduCassPlcHomeStub"
    )


def test_full_method_path_reduces_to_stub_attribute():
    assert (
        _rpc_name("/robonix.contracts.RobonixPrimitiveHduCassPlcMove/Move")
        == "Move"
    )


def test_bare_method_name_is_unchanged():
    assert _rpc_name("Home") == "Home"


def _ok(te=0, status=0):
    return SimpleNamespace(
        transport_ok=True, transport_error=te, plc_status=status, plc_err=0,
        elapsed_s=0.0, limit_detail="",
    )


def _client():
    bindings = {
        "move": Binding("127.0.0.1:1", "robonix.contracts.RobonixPrimitiveHduCassPlcMove", "/robonix.contracts.RobonixPrimitiveHduCassPlcMove/Move"),
        "home": Binding("127.0.0.1:1", "robonix.contracts.RobonixPrimitiveHduCassPlcHome", "/robonix.contracts.RobonixPrimitiveHduCassPlcHome/Home"),
    }
    client = PrimitiveClient(bindings)
    return client


def test_run_trajectory_sends_one_move_per_point(monkeypatch):
    client = _client()
    calls = []

    class _PB2:
        @staticmethod
        def Move_Request(**kwargs):
            return SimpleNamespace(**kwargs)

    monkeypatch.setattr("plot.primitive_client._pb2", lambda: _PB2)
    monkeypatch.setattr(
        client, "_rpc",
        lambda key: (lambda req, timeout=None: (calls.append((key, req)), _ok())[1]),
    )
    points = [SimpleNamespace(x=1.0, y=2.0, z=-46.0), SimpleNamespace(x=1.0, y=2.0, z=-50.0)]
    result = client.run_trajectory(points, timeout_s=5)
    assert result.success and result.points_completed == 2
    assert [c[0] for c in calls] == ["move", "move"]
    assert calls[0][1].coord_system == 1
    assert calls[0][1].position == [1.0, 2.0, -46.0]


def test_run_trajectory_stops_on_first_failure(monkeypatch):
    client = _client()
    seen = []

    class _PB2:
        @staticmethod
        def Move_Request(**kwargs):
            return SimpleNamespace(**kwargs)

    monkeypatch.setattr("plot.primitive_client._pb2", lambda: _PB2)

    def fake_rpc(key):
        def call(req, timeout=None):
            seen.append(req.position)
            if len(seen) == 2:
                return SimpleNamespace(
                    transport_ok=True, transport_error=0, plc_status=4,
                    plc_err=0, elapsed_s=0.0, limit_detail="",
                )
            return _ok()
        return call

    monkeypatch.setattr(client, "_rpc", fake_rpc)
    points = [SimpleNamespace(x=i, y=0.0, z=-46.0) for i in range(3)]
    result = client.run_trajectory(points, timeout_s=5)
    assert not result.success
    assert result.points_completed == 1
    assert len(seen) == 2
    assert "plc_status=4" in result.message


def test_home_wraps_primitive_response(monkeypatch):
    client = _client()
    monkeypatch.setattr("plot.primitive_client._pb2", lambda: SimpleNamespace(
        Home_Request=lambda: SimpleNamespace()))
    monkeypatch.setattr(client, "_rpc", lambda key: (lambda req, timeout=None: _ok()))
    res = client.home(timeout_s=5)
    assert res.success


def test_get_geometry_reads_plotter_config(monkeypatch):
    client = _client()
    fake = SimpleNamespace(
        x_min=0.0, x_max=180.0, y_min=0.0, y_max=150.0, z_up=-46.0, z_down=-50.0,
    )
    monkeypatch.setattr(
        "plot.primitive_client.plotter_config", SimpleNamespace(
            load=lambda: (fake, "config/plotter.yaml"),
            PlotterConfigError=ValueError,
        ),
    )
    geo = client.get_geometry()
    assert geo.z_up == -46.0 and geo.x_max == 180.0

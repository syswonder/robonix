"""SdkBackend conversions, checked against a stub of the native binding."""

from types import SimpleNamespace

import pytest

from slamware_sdk_chassis.backend import NAV_FAILED, NAV_RUNNING, NAV_SUCCESS, BackendError
from slamware_sdk_chassis.config import validate
from slamware_sdk_chassis.sdk_backend import SdkBackend, occupancy


class StubPlatform:
    def __init__(self):
        self.calls = []
        self.params = {"base.max_moving_speed": "0.8"}
        self.status = "running"
        self.fail = False

    def __getattr__(self, name):
        def call(*args):
            if self.fail:
                raise RuntimeError("link down")
            self.calls.append((name, args))
            return {
                "odometry": (1.0, 2.0, 0.5, 0.1, 0.0, 0.2),
                "laser_points": [(0.1, 2.0, True)],
                "imu": (0.0, 0.0, 0.3, 0.0, 0.0, 9.8),
                "health": {"battery_percent": 64, "charging": True,
                           "error_codes": [0x1001], "estop": False},
                "system_parameter": self.params.get(args[0] if args else "", ""),
                "nav_status": self.status,
                "grid": (0.05, 2, 2, -1.0, -1.0, bytes([0, 1, 127, 200])),
                "mapping": True,
                "map_pose": (3.0, 4.0, 0.1),
                "emergency_stop": False,
            }.get(name)
        return call


@pytest.fixture
def stub():
    return StubPlatform()


@pytest.fixture
def backend(stub):
    b = SdkBackend(binding=SimpleNamespace(Platform=lambda: stub))
    b.connect(validate({"sdk_host": "robot.example"}))
    return b


def test_occupancy_values():
    assert [occupancy(v) for v in (0, 1, 127, 128, 255)] == [-1, 0, 0, 100, 100]


def test_connect_needs_host():
    with pytest.raises(BackendError, match="sdk_host"):
        SdkBackend(binding=SimpleNamespace(Platform=StubPlatform)).connect(validate({}))


def test_connect_passes_port_and_timeout(stub, backend):
    assert stub.calls[0] == ("connect", ("robot.example", 1445, 10000))


def test_sensor_conversions(backend):
    odom = backend.odometry()
    assert (odom.x, odom.yaw, odom.wz) == (1.0, 0.5, 0.2)
    assert backend.imu().angular_velocity == (0.0, 0.0, 0.3)
    health = backend.health()
    assert health.battery_percent == 64 and health.charging is True
    assert health.faults == ["code_00001001"]
    grid = backend.map_grid()
    assert grid.data == [-1, 0, 0, 100] and (grid.width, grid.height) == (2, 2)


def test_navigation_speed_ratio_and_states(stub, backend):
    backend.nav_start(1.0, 2.0, 0.3, 0.4)
    assert stub.calls[-1] == ("nav_start", (1.0, 2.0, 0.3, 0.5))
    backend.nav_set_speed(0.8)
    assert stub.calls[-1] == ("nav_start", (1.0, 2.0, 0.3, 1.0))
    assert backend.nav_poll() == NAV_RUNNING
    stub.status = "success"
    assert backend.nav_poll() == NAV_SUCCESS
    stub.status = "failed"
    assert backend.nav_poll() == NAV_FAILED
    assert backend.nav_max_speed() == 0.8


def test_unknown_ceiling_blocks_navigation(stub, backend):
    stub.params["base.max_moving_speed"] = "high"
    assert backend.nav_max_speed() is None
    with pytest.raises(BackendError):
        backend.nav_start(1.0, 0.0, 0.0, 0.2)


def test_configured_ceiling_is_the_fallback_reference(stub):
    stub.params["base.max_moving_speed"] = "high"
    b = SdkBackend(binding=SimpleNamespace(Platform=lambda: stub))
    b.connect(validate({"sdk_host": "robot.example", "nav_max_linear_mps": 0.4}))
    b.nav_start(1.0, 0.0, 0.0, 0.2)
    assert stub.calls[-1] == ("nav_start", (1.0, 0.0, 0.0, 0.5))


def test_map_modes(stub, backend):
    assert backend.map_mode() == "mapping"
    backend.map_set_mode("localization")
    assert stub.calls[-1] == ("set_mapping", (False,))


def test_sdk_errors_become_backend_errors(stub, backend):
    stub.fail = True
    with pytest.raises(BackendError, match="link down"):
        backend.set_velocity(0.1, 0.0)
    with pytest.raises(BackendError):
        backend.estop_engaged()


def test_missing_binding_is_a_backend_error(monkeypatch):
    import builtins
    real_import = builtins.__import__

    def fake_import(name, *args, **kwargs):
        if name == "_slamware_sdk":
            raise ImportError(name)
        return real_import(name, *args, **kwargs)

    monkeypatch.setattr(builtins, "__import__", fake_import)
    with pytest.raises(BackendError, match="not built"):
        SdkBackend().connect(validate({"sdk_host": "robot.example"}))

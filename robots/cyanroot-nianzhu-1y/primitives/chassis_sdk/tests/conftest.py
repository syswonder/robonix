"""Package-specific fixtures for the shared conformance suite.

Builds the facade described in spec/BEHAVIOR.md section 2 on top of this
package's contract layer, the fake chassis, and a virtual clock. Only this
file knows the package name; tests/conformance/ stays package-neutral.
"""

import sys
from pathlib import Path

import pytest

sys.path.insert(0, str(Path(__file__).resolve().parents[1]))
sys.path.insert(0, str(Path(__file__).resolve().parent / "conformance"))

from slamware_sdk_chassis import sensors  # noqa: E402
from slamware_sdk_chassis.core import ChassisCore  # noqa: E402
from slamware_sdk_chassis.fake import FakeChassis, VirtualClock  # noqa: E402
from slamware_sdk_chassis.mapping import MapStore  # noqa: E402


class Facade:
    def __init__(self, maps_dir):
        self.clock = VirtualClock()
        self.fake = FakeChassis(self.clock)
        self.core = ChassisCore(lambda cfg: self.fake, self.clock,
                                store_factory=lambda cfg: MapStore(maps_dir))
        core = self.core
        # Lifecycle and configuration.
        self.activate, self.deactivate = core.activate, core.deactivate
        self.shutdown = core.shutdown
        self.state = lambda: core.state
        self.config = lambda: dict(core.cfg or {})
        # Time.
        self.now = self.clock.now
        self.advance = self.clock.sleep
        self.schedule = self.clock.schedule
        # Contract calls.
        self.move, self.twist = core.motion.move, core.motion.twist
        nav = core.navigation
        self.navigate, self.nav_status, self.nav_cancel = nav.navigate, nav.status, nav.cancel
        self.set_speed_limit, self.get_speed_limit = nav.set_speed_limit, nav.get_speed_limit
        self.adjust_speed = nav.adjust_speed
        for name in ("save_map", "load_map", "list_maps", "delete_map", "switch_mode",
                     "get_mode", "get_pose", "pose_estimate", "reset_map"):
            setattr(self, name, getattr(core.maps, name))
        for name in ("odom", "scan", "imu", "health_state", "map_pose", "occupancy_grid"):
            setattr(self, name, (lambda fn: lambda: fn(core))(getattr(sensors, name)))
        # Fake chassis controls.
        self.fake_set = self.fake.set
        self.fake_finish_navigation = self.fake.finish_navigation
        self.fake_state = self.fake.state
        self.velocity_log = lambda: list(self.fake.velocity_log)

    def init(self, config=None):
        reply = self.core.init(config)
        if reply["ok"]:
            self.clock.every(self.core.cfg["control_period_sec"], self.core.tick)
        return reply

    def last_velocity(self):
        v, w = self.fake.velocity
        return (v, 0.0, w)


@pytest.fixture
def bare_chassis(tmp_path):
    return Facade(tmp_path / "maps")


@pytest.fixture
def chassis(bare_chassis):
    assert bare_chassis.init({})["ok"]
    assert bare_chassis.activate()["ok"]
    return bare_chassis

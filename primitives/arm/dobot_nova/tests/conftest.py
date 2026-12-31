# SPDX-License-Identifier: MulanPSL-2.0
"""Exercise the pinned adapter against synthetic V4 replies and a private clock."""
import copy
import json
from types import SimpleNamespace

import pytest

from dobot_nova.hardware import Hardware
from simulated_dobot import Controller


@pytest.fixture(autouse=True)
def controller(monkeypatch):
    controller = Controller()
    sdk = SimpleNamespace(DobotRobot=lambda *args, **kwargs: controller,
                          CoordinateType=SimpleNamespace(CARTESIAN=1))
    monkeypatch.setattr("handeye.robot._load_sdk", lambda path: sdk)
    clock = SimpleNamespace(monotonic=lambda: controller.now, sleep=controller.tick)
    monkeypatch.setattr("handeye.robot.time", clock)
    monkeypatch.setattr("dobot_nova.hardware.time", clock)
    return controller


@pytest.fixture
def settings(tmp_path):
    config = {
        "robot": {"host": "offline.invalid"},
        "motion": {"enabled": True, "speed_mm_s": 50,
                   "workspace_min_mm": [220, -90, -90], "workspace_max_mm": [630, 0, 620]},
        "tcp": {"flange_to_tcp_mm_deg": [0, 0, 174, 0, 0, 0], "measured_and_verified": True},
    }
    path = tmp_path / "installation.json"
    path.write_text(json.dumps(config))
    path.chmod(0o600)
    tmp_path.chmod(0o700)
    return {"calibration_config": str(path), "operation_dir": str(tmp_path),
            "motion_enabled": True, "require_task_owner": False}


@pytest.fixture
def arm(settings, controller):
    hardware = Hardware()
    hardware.initialize(settings)
    hardware.activate()
    initial = copy.deepcopy(controller.packet)
    yield hardware
    if not hardware.wait(0):
        controller.packet = initial
        controller.tick()
        hardware.deactivate()

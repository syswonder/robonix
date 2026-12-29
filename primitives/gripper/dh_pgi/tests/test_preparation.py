# SPDX-License-Identifier: MulanPSL-2.0
"""Exercise independent and shared preparation on the simulated Modbus line."""
from contextlib import closing
import json
from pathlib import Path
from unittest.mock import Mock

import pytest
from pgi_hand.motion import MotionRejected
from pgi_hand.protocol import CommandRejected, OutcomeUnknown
from robonix_device_guard import Guard, Unavailable

from dh_pgi.hardware import Hardware
from simulated_pgi import settled


@pytest.fixture
def shared(settings, tmp_path, port, request):
    if hasattr(request, "param"):
        path = Path(settings["calibration_config"])
        config = json.loads(path.read_text())
        config["gripper"] = request.param
        path.write_text(json.dumps(config))
    with closing(Guard(tmp_path, "task")) as task, closing(Guard(tmp_path)) as arm:
        device = Hardware()
        device.initialize(dict(settings, require_task_owner=True))
        device.activate()
        try:
            digest = device._installation.digest
            arm.publish_session("arm-session", digest)
            task.check_task("pick", claim=True)
            context = Mock()
            context.is_active.return_value = True
            context.invocation_metadata.return_value = (
                ("x-robonix-task-id", "pick"), ("x-robonix-arm-session", "arm-session"),
                ("x-robonix-gripper-session", device.session()), ("x-robonix-config-sha256", digest))
            yield device, context
        finally:
            port.failure = ""
            port.on_read = lambda address: None
            port.registers.update({0x0200: 1, 0x0201: 1, 0x0202: port.registers[0x0103], 0x0402: 0,
                                   0x0101: device.settings.force_setpoint_percent,
                                   0x0104: device.settings.speed_setpoint_percent})
            device.deactivate()


@pytest.mark.parametrize("shared", [{"force_setpoint_percent": 20, "speed_setpoint_percent": 30}],
                         indirect=True)
@pytest.mark.parametrize("width,target", [(0.0, 0), (.024, 300)])
def test_owned_gripper_sends_one_target_and_observes_contact(shared, port, caplog, width, target):
    device, context = shared
    port.registers.update({0x0104: 30, 0x0103: 1000, 0x0202: 1000})
    samples = iter([(0, 810), (0, 590), (2, 452)])

    def travel(address):
        if address == 0x0201 and port.targets == [target]:
            port.registers[0x0201], port.registers[0x0202] = next(samples, (2, 452))

    port.on_read = travel
    with caplog.at_level("INFO", logger="dh_pgi.hardware"):
        device.move(width, context)
        settled(device)
        reading = device.status()
        assert not reading.fault and reading.hand["grip_status_raw"] == 2
        assert reading.hand["position_raw"] == 452
        device.move(.080, context)
        settled(device)
    assert port.targets == [target, 1000] and not port.preparations
    assert device.status().hand["position_raw"] == 1000
    rows = [json.loads(line.removeprefix("PGI feedback ")) for line in caplog.messages
            if line.startswith("PGI feedback ")]
    assert [(r["target_position_raw"], r["position_raw"], r["grip_status_raw"]) for r in rows[:4]] == [
        (1000, 1000, 1), (target, 810, 0), (target, 590, 0), (target, 452, 2)]
    assert rows[-1]["position_raw"] == rows[-1]["target_position_raw"] == 1000
    assert all(r["speed_setpoint_percent"] == 30 and r["force_setpoint_percent"] == 20 for r in rows)


def test_prepare_only_once_then_move(shared, port):
    device, context = shared
    port.registers.update({0x0200: 0, 0x0101: 100, 0x0104: 100, 0x0202: 1000, 0x0103: 1000})
    assert device.status().fault and not port.preparations

    def initialization(address):
        if address == 0x0200 and port.preparations:
            port.registers[address] = next(initializing, 1)

    initializing = iter((2, 0, 1))
    port.on_read = initialization
    device.prepare(device.session(), context)
    assert not device.status().fault and not device._guard.pending()
    device.prepare(device.session(), context)
    assert port.preparations == [(0x0100, 1), (0x0101, 20), (0x0104, 1)]
    assert not port.targets
    device.move(.0784, context)
    settled(device)
    assert port.targets == [980]


@pytest.mark.parametrize("shared", [{"force_setpoint_percent": 35, "speed_setpoint_percent": 7}],
                         indirect=True)
def test_prepare_applies_only_changed_configuration(shared, port):
    device, context = shared
    port.registers[0x0101] = 35
    device.prepare(device.session(), context)
    assert port.preparations == [(0x0104, 7)]
    port.registers[0x0101] = 20
    device.prepare(device.session(), context)
    assert port.preparations == [(0x0104, 7), (0x0101, 35)]
    assert not device.status().fault and not port.targets


@pytest.mark.parametrize("register,value", [(0x0201, 0), (0x0201, 2), (0x0201, 3), (0x0200, 2),
                                            (0x0402, 1), (0x0202, 501)])
def test_prepare_requires_idle_empty_hand(shared, port, register, value):
    device, context = shared
    port.registers.update({0x0104: 100, register: value})
    with pytest.raises(MotionRejected):
        device.prepare(device.session(), context)
    assert not port.preparations and not port.targets


def test_owned_gripper_rechecks_contact_before_explicit_opening(shared, port, tmp_path):
    device, context = shared
    port.registers[0x0201] = 2
    assert not device.status().fault
    port.registers[0x0201] = 3
    assert device.status().fault
    assert not device._guard.pending() and not (tmp_path / "gripper.unconfirmed").exists()
    with pytest.raises(MotionRejected):
        device.move(.0416, context)
    assert not port.targets
    port.registers[0x0201] = 1
    device.move(.0416, context)
    settled(device)
    assert port.targets == [520] and not device.status().fault


def test_wrong_session_owner_and_cancellation_do_not_write(shared, port):
    device, context = shared
    port.registers[0x0200] = 0
    with pytest.raises(Unavailable):
        device.prepare("old-session", context)
    context.is_active.side_effect = [True, False]
    with pytest.raises(MotionRejected):
        device.prepare(device.session(), context)
    context.invocation_metadata.return_value = ()
    with pytest.raises(Unavailable):
        device.prepare(device.session(), context)
    assert not port.preparations and not port.targets and not device._guard.pending()


@pytest.mark.parametrize("failure", ["lost", "echo-crc"])
def test_verified_setting_after_failed_reply_is_not_sent_twice(shared, port, failure):
    device, context = shared
    port.registers.update({0x0101: 100, 0x0104: 100})
    port.failure = failure
    with pytest.raises((OutcomeUnknown, TimeoutError)):
        device.prepare(device.session(), context)
    assert port.preparations == [(0x0101, 20)]
    assert not device._guard.pending()
    port.failure = ""
    device.prepare(device.session(), context)
    assert port.preparations == [(0x0101, 20), (0x0104, 1)]


@pytest.mark.parametrize("failure", ["short", "readback"])
def test_unconfirmed_configuration_prevents_following_writes(shared, port, failure):
    device, context = shared
    port.registers.update({0x0101: 100, 0x0104: 100})
    port.failure = failure
    with pytest.raises((OutcomeUnknown, TimeoutError)):
        device.prepare(device.session(), context)
    with pytest.raises(Unavailable):
        device.prepare(device.session(), context)
    assert port.preparations == [(0x0101, 20)] and not port.targets
    assert device._guard.pending()


def test_rejected_initialization_is_not_retried(shared, port):
    device, context = shared
    port.registers[0x0200] = 0
    port.failure = "reject"
    with pytest.raises(CommandRejected):
        device.prepare(device.session(), context)
    assert port.preparations == [(0x0100, 1)] and not device._guard.pending()


@pytest.mark.parametrize("failure", ["lost", "contact", "canceled", "timeout"])
def test_interrupted_initialization_never_sends_setpoints(shared, port, failure):
    device, context = shared
    port.registers.update({0x0200: 0, 0x0101: 100, 0x0104: 100})

    def observe(address):
        if port.preparations and address == 0x0200:
            if failure == "contact":
                port.registers[0x0201] = 2
            elif failure == "canceled":
                context.is_active.return_value = False
            elif failure == "timeout":
                raise TimeoutError("No initialization status")

    port.on_read = observe
    if failure == "lost":
        port.failure = failure
    with pytest.raises((TimeoutError, MotionRejected)):
        device.prepare(device.session(), context)
    assert port.preparations == [(0x0100, 1)] and not port.targets
    assert device._guard.pending() == (failure in ("contact", "timeout"))


def test_standalone_status_and_move_never_prepare(pgi, port):
    port.registers[0x0200] = 0
    assert pgi.status().fault
    with pytest.raises(MotionRejected):
        pgi.move(.0384)
    assert not port.preparations and not port.targets


def test_independent_prepare_and_full_travel_without_arm(settings, port):
    Path(settings["calibration_config"]).write_text(json.dumps({
        "motion_enabled": True, "max_travel_raw": 1000, "gripper": {"speed_setpoint_percent": 30},
    }))
    port.registers.update({0x0200: 0, 0x0101: 100, 0x0104: 100, 0x0202: 1000, 0x0103: 1000})
    device = Hardware()
    device.initialize(settings)
    device.activate()
    try:
        assert device.status().fault and not port.preparations
        context = Mock()
        context.invocation_metadata.return_value = ()
        device.prepare(device.session(), context)
        device.prepare(device.session(), context)
        assert port.preparations == [(0x0100, 1), (0x0101, 20), (0x0104, 30)]
        for gap in (0., .080):
            device.move(gap)
            settled(device)
        assert port.targets == [0, 1000] and not device.status().fault
    finally:
        device.deactivate()


@pytest.mark.parametrize("blocked", ["owner", "session", "motion", "opening", "held", "pending"])
def test_independent_prepare_checks_authority_and_empty_jaws(settings, port, tmp_path, blocked):
    Path(settings["calibration_config"]).write_text('{"motion_enabled": true}')
    if blocked in ("motion", "opening"):
        settings["motion_enabled" if blocked == "motion" else "enable_opening"] = False
    device = Hardware()
    device.initialize(settings)
    device.activate()
    try:
        if blocked in ("owner", "pending"):
            (tmp_path / blocked).touch(mode=0o600)
            (tmp_path / blocked).write_text("other")
        if blocked == "held":
            port.registers[0x0201] = 2
        else:
            port.registers[0x0104] = 99
        context = Mock()
        context.invocation_metadata.return_value = ()
        with pytest.raises((Unavailable, MotionRejected, ValueError)):
            device.prepare("old" if blocked == "session" else device.session(), context)
        assert not port.preparations and not port.targets
    finally:
        port.registers[0x0104] = 1
        device.deactivate()

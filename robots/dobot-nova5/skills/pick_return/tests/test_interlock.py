# SPDX-License-Identifier: MulanPSL-2.0
"""Exercise both real command entry points in separate processes with simulated devices."""
import multiprocessing
import os
from pathlib import Path
import sys
from types import SimpleNamespace
from unittest.mock import patch

import pytest
from robonix_device_guard import Busy, Unavailable

from dh_pgi.hardware import Hardware
from simulated_pgi import Port, pgi, port, settings


TARGET = 0.0384


def receive(pipe):
    assert pipe.poll(8), "Timed out waiting for simulated device"
    return pipe.recv()


def arm_peer(pipe, settings):
    root = Path(__file__).resolve().parents[5] / "primitives/arm/dobot_nova"
    sys.path.insert(0, str(root))
    sys.path.insert(0, str(root / "tests"))
    from dobot_nova.hardware import Hardware as Arm
    from simulated_dobot import Controller

    controller = Controller()
    sdk = SimpleNamespace(DobotRobot=lambda *args, **kwargs: controller,
                          CoordinateType=SimpleNamespace(CARTESIAN=1))
    clock = SimpleNamespace(monotonic=lambda: controller.now, sleep=controller.tick)

    def dispatch(*args, **kwargs):
        if action == "crash":
            os._exit(19)
        pipe.send("sent")
        assert receive(pipe) == "resume"
        return controller.move(*args, **kwargs)

    controller.motion.MovL.side_effect = dispatch
    with (patch("handeye.robot._load_sdk", return_value=sdk),
          patch("handeye.robot.time", clock), patch("dobot_nova.hardware.time", clock)):
        arm = Arm()
        arm.initialize(settings)
        arm.activate()
        pipe.send("ready")
        while True:
            action = receive(pipe)
            if action == "close":
                arm.deactivate()
                return
            if action == "shutdown":
                with pytest.raises(Unavailable, match="verification"):
                    arm.deactivate()
                pipe.send("unconfirmed")
                return
            if action == "read":
                pipe.send(arm.status()["arm_samples"][0]["state"]["mode"])
                continue
            try:
                arm.move_tcp([.6, -.02, .086], [1, 0, 0, 0])
            except (Busy, Unavailable) as error:
                pipe.send(type(error).__name__)
            else:
                pipe.send("arrived")


@pytest.fixture
def arm(settings):
    ctx = multiprocessing.get_context("spawn")
    parent, child = ctx.Pipe()
    peer = ctx.Process(target=arm_peer, args=(child, settings))
    peer.start()
    child.close()
    try:
        assert receive(parent) == "ready"
        yield parent, peer
        if peer.is_alive():
            parent.send("close")
            peer.join(8)
            assert peer.exitcode == 0
    finally:
        parent.close()
        if peer.is_alive():
            peer.terminate()
        peer.join(5)


def test_both_directions_and_live_arm_feedback(arm, pgi, port):
    pipe, _ = arm
    pipe.send("move")
    assert receive(pipe) == "sent"
    with pytest.raises(Busy):
        pgi.move(TARGET)
    with pytest.raises(Busy):
        pgi.status()
    assert not port.targets
    pipe.send("resume")
    assert receive(pipe) == "arrived"

    port.on_write = lambda target: port.registers.update({0x0201: 0})
    pgi.move(TARGET)
    assert pgi.status().hand["grip_status_raw"] == 0
    pipe.send("move")
    assert receive(pipe) == "Busy"
    pipe.send("read")
    assert receive(pipe) == 5
    port.arrive(480)
    with pgi._state:
        assert pgi._state.wait_for(lambda: not pgi._worker, timeout=3)
    pipe.send("move")
    assert receive(pipe) == "sent"
    pipe.send("resume")
    assert receive(pipe) == "arrived"


def test_unopened_gripper_port_does_not_lock_independent_arm(arm, settings):
    gripper = Hardware()
    gripper.initialize(settings)
    with patch("dh_pgi.hardware.serial.Serial", side_effect=FileNotFoundError):
        with pytest.raises(FileNotFoundError):
            gripper.activate()
    pipe, _ = arm
    pipe.send("move")
    assert receive(pipe) == "sent"
    pipe.send("resume")
    assert receive(pipe) == "arrived"


def test_arm_crash_blocks_gripper(arm, pgi, port):
    pipe, peer = arm
    pipe.send("crash")
    peer.join(5)
    assert peer.exitcode == 19
    with pytest.raises(Unavailable):
        pgi.move(TARGET)
    assert pgi.status().fault
    assert not port.targets


def gripper_crash(settings):
    port = Port()
    port.on_write = lambda _: os._exit(21)
    with patch("dh_pgi.hardware.serial.Serial", return_value=port):
        gripper = Hardware()
        gripper.initialize(settings)
        gripper.activate()
        gripper.move(TARGET)


def test_gripper_crash_blocks_arm(arm, settings):
    pipe, _ = arm
    peer = multiprocessing.get_context("spawn").Process(target=gripper_crash, args=(settings,))
    peer.start()
    peer.join(8)
    if peer.is_alive():
        peer.terminate()
        peer.join(3)
    assert peer.exitcode == 21
    pipe.send("move")
    assert receive(pipe) == "Unavailable"


def test_failed_contact_blocks_arm_even_without_pending_write(arm, pgi, port):
    pipe, _ = arm
    port.registers[0x0201] = 3
    assert pgi.status().fault
    pipe.send("move")
    assert receive(pipe) == "Unavailable"


def test_arm_fault_during_preflight_blocks_first_write(arm, pgi, port, tmp_path):
    pipe, _ = arm

    def report_fault(address):
        if address == 0x0104:
            port.on_read = lambda _: None
            pipe.send("shutdown")
            assert receive(pipe) == "unconfirmed"
            arm[1].join(5)
            assert arm[1].exitcode == 0

    port.on_read = report_fault
    with pytest.raises(Unavailable):
        pgi.move(TARGET)
    assert (tmp_path / "arm.unconfirmed").exists()
    assert not port.targets


def test_lost_contact_after_confirmation_blocks_arm(arm, pgi, port):
    pipe, _ = arm
    port.on_write = lambda _: port.registers.update({0x0201: 2, 0x0202: 492})
    pgi.move(TARGET)
    with pgi._state:
        assert pgi._state.wait_for(lambda: not pgi._worker, timeout=3)
    port.arrive(480)
    assert pgi.status().fault
    pipe.send("move")
    assert receive(pipe) == "Unavailable"

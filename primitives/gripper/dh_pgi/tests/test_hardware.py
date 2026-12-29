# SPDX-License-Identifier: MulanPSL-2.0
from contextlib import closing
from pathlib import Path
import time
import threading
from concurrent.futures import ThreadPoolExecutor
from unittest.mock import Mock

import pytest
from pgi_hand.motion import MotionRejected, MotionUnknown
from pgi_hand.protocol import CommandRejected, ModbusError, OutcomeUnknown, READABLE_REGISTERS
from robonix_device_guard import Busy, Guard, Unavailable

from dh_pgi import hardware
from dh_pgi.hardware import Hardware
from simulated_pgi import settled


CLOSE_WIDTH_M = 0.0384


def test_only_active_peer_failure_blocks_owned_gripper(tmp_path, settings, port):
    device = Hardware()
    device.initialize(dict(settings, require_task_owner=True))
    device.activate()
    try:
        with closing(Guard(tmp_path, require_task_owner=True)) as arm:
            arm.mark_pending(stop_failed=True)
            assert device.status().fault
            with pytest.raises(Unavailable):
                device.move(CLOSE_WIDTH_M)
        assert not device.status().fault
        assert not port.targets
    finally:
        device.deactivate()


@pytest.mark.parametrize("prior", [None, "pending", "owner", "gripper.unconfirmed"])
def test_port_open_failure_preserves_existing_interlocks(settings, port, tmp_path, prior):
    if prior:
        (tmp_path / prior).write_text("existing")
    device = Hardware()
    device.initialize(settings)
    hardware.serial.Serial.side_effect = FileNotFoundError
    with pytest.raises(FileNotFoundError):
        device.activate()
    device.deactivate()
    assert not port.targets and not port.reads
    assert (tmp_path / "gripper.unconfirmed").exists() == bool(prior)
    if prior:
        assert (tmp_path / prior).read_text() == "existing"
    else:
        hardware.serial.Serial.side_effect = None
        device.activate()
        assert not device.status().fault
        device.deactivate()


@pytest.mark.parametrize("address,value", [(0x0200, 0), (0x0101, 25), (0x0104, 2)])
def test_idle_configuration_error_blocks_writes_without_claiming_a_failed_stop(
        settings, port, tmp_path, address, value):
    original = port.registers[address]
    port.registers[address] = value
    device = Hardware()
    device.initialize(settings)
    device.activate()
    assert device.status().fault
    with pytest.raises(MotionRejected):
        device.move(CLOSE_WIDTH_M)
    port.registers[address] = original
    assert not device.status().fault
    device.deactivate()
    assert not port.targets and not (tmp_path / "gripper.unconfirmed").exists()


def test_first_preflight_setpoint_mismatch_rejects_without_marking_a_stop(pgi, port, tmp_path):
    port.registers[0x0101] = 25
    with pytest.raises(MotionRejected):
        pgi.move(CLOSE_WIDTH_M)
    assert pgi.status().fault and not port.targets
    assert not (tmp_path / "gripper.unconfirmed").exists()
    port.registers[0x0101] = 20
    pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    assert port.targets == [480]


def test_new_task_rechecks_idle_gripper_after_read_error_or_wrong_speed(settings, port, tmp_path):
    device = Hardware()
    device.initialize(dict(settings, require_task_owner=True))
    device.activate()
    try:
        with closing(Guard(tmp_path, "task")) as task:
            task.check_task("first", claim=True)
            port.failure = "timeout"
            with pytest.raises(TimeoutError):
                device.status()
            port.failure = ""
            port.registers[0x0104] = 2
            assert device.status().fault
            task.check_task("second", claim=True, previous="first")
            port.registers[0x0104] = 1
            assert not device.status().fault
            assert not task.pending() and not port.targets
    finally:
        device.deactivate()


def test_idle_setpoint_after_completed_command_is_rechecked(pgi, port, tmp_path):
    pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    port.registers[0x0101] = 25
    assert pgi.status().fault
    with pytest.raises(MotionRejected):
        pgi.move(.04)
    assert not (tmp_path / "gripper.unconfirmed").exists()
    port.registers[0x0101] = 20
    assert not pgi.status().fault
    pgi.move(.04)
    settled(pgi)
    assert len(port.targets) == 2


def test_exclusive_activation_reads_without_writes(settings, port):
    device = Hardware()
    device.initialize(settings)
    hardware.serial.Serial.assert_not_called()
    device.activate()
    hardware.serial.Serial.assert_called_once_with(settings["serial_port"], baudrate=115200,
                                                    timeout=.25, write_timeout=.25, exclusive=True)
    assert port.reads == list(READABLE_REGISTERS)
    first = device.status()
    assert first.hand == dict(initialization_raw=1, grip_status_raw=1, position_raw=500,
                              io_mode_raw=0, force_setpoint_percent=20,
                              target_position_raw=500, speed_setpoint_percent=1)
    assert first.stamp_ns <= time.time_ns()
    other = Hardware()
    other.initialize(settings)
    with pytest.raises(Busy):
        other.activate()
    device.deactivate()
    device.activate()
    with pytest.raises(Unavailable):
        device.status(first.session_id)
    device.deactivate()
    assert not port.targets


@pytest.mark.parametrize("value", [
    -0.001, 0.081, 0.03832, 0.04168, 0.04004, 0.040, float("inf"), float("nan")])
def test_bad_target_is_never_clamped(pgi, port, value):
    with pytest.raises(MotionRejected):
        pgi.move(value)
    assert not port.targets


@pytest.mark.parametrize("address,value", [(0x0200, 0), (0x0402, 1), (0x0201, 0),
                                           (0x0201, 2), (0x0201, 3), (0x0201, 7),
                                           (0x0101, 21), (0x0104, 2), (0x0103, 510),
                                           (0x0202, 1001)])
def test_fresh_register_guards(pgi, port, address, value):
    port.registers[address] = value
    with pytest.raises((Unavailable, MotionRejected)):
        pgi.move(CLOSE_WIDTH_M)
    assert not port.targets


def test_small_steps_and_release_from_contact(pgi, port):
    pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    assert pgi.status().hand["position_raw"] == 480
    port.registers.update({0x0201: 2, 0x0103: 475})
    with pytest.raises(MotionRejected):
        pgi.move(0.0368)
    pgi.move(0.040)
    settled(pgi)
    assert port.targets == [480, 500]


@pytest.mark.parametrize("drift", [0, 2, 3])
def test_contact_requires_three_tenths_of_a_second_and_two_tick_stability(pgi, port, tmp_path, drift):
    def touch(target):
        port.registers.update({0x0201: 2, 0x0202: 492})

    port.on_write = touch
    pgi.move(CLOSE_WIDTH_M)
    started = time.monotonic()
    assert (tmp_path / "pending").exists()
    assert pgi.status().hand["grip_status_raw"] == 2
    with pytest.raises(Busy):
        pgi.move(0.040)
    port.registers[0x0202] += drift
    settled(pgi)
    assert bool(pgi.status().fault) == (drift > 2)
    if drift <= 2:
        assert time.monotonic() - started >= .3
        assert not (tmp_path / "pending").exists()
    assert port.targets == [480]


@pytest.mark.parametrize("status", [1, 3])
def test_contact_loss_fails_observation_without_latching(pgi, port, tmp_path, status):
    port.on_write = lambda target: port.registers.update({0x0201: 2, 0x0202: target})
    pgi.move(CLOSE_WIDTH_M)
    assert pgi.status().hand["grip_status_raw"] == 2
    sequence = iter((status, 1))

    def after_contact(address):
        if address == 0x0201:
            port.registers[address] = next(sequence, 1)

    port.on_read = after_contact
    settled(pgi)
    assert pgi.status().fault
    assert port.targets == [480]
    assert not (tmp_path / "gripper.unconfirmed").exists()
    port.on_write = port.arrive
    pgi.move(.04)
    settled(pgi)
    assert port.targets == [480, 500]


@pytest.mark.parametrize("failure", ["echo", "echo-crc", "lost"])
def test_failed_echo_is_not_retried_or_latched_after_verified_arrival(pgi, port, tmp_path, failure):
    port.failure = failure
    with pytest.raises(OutcomeUnknown):
        pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    port.failure = ""
    assert port.targets == [480] and not pgi.status().fault
    assert not (tmp_path / "gripper.unconfirmed").exists()
    assert not (tmp_path / "pending").exists()
    pgi.move(.04)
    settled(pgi)
    assert port.targets == [480, 500]


@pytest.mark.parametrize("failure", ["short", "readback"])
def test_unresolved_write_never_retried_even_after_restart(pgi, settings, port, tmp_path, failure):
    port.failure = failure
    with pytest.raises((OutcomeUnknown, MotionUnknown)):
        pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    port.failure = ""
    assert pgi.status().fault
    assert (tmp_path / "pending").exists()
    pgi.deactivate()
    other = Hardware()
    other.initialize(settings)
    other.activate()
    with pytest.raises(Unavailable):
        other.move(0.040)
    other.deactivate()
    assert port.targets == [480]


@pytest.mark.parametrize("failure", ["timeout", "disconnect", "crc"])
@pytest.mark.parametrize("preflight", [False, True])
def test_idle_read_error_rechecks_registers_on_new_request(pgi, port, failure, preflight, tmp_path):
    session = pgi.session()
    port.failure = failure
    with pytest.raises((ModbusError, OSError)):
        if preflight:
            pgi.move(CLOSE_WIDTH_M)
        else:
            pgi.status()
    assert not (tmp_path / "gripper.unconfirmed").exists()
    assert not (tmp_path / "pending").exists()
    port.failure = ""
    port.registers[0x0104] = 2
    with pytest.raises(MotionRejected):
        pgi.move(CLOSE_WIDTH_M)
    assert not port.targets
    port.registers[0x0104] = 1
    assert not pgi.status(session).fault
    pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    assert port.targets == [480]


def test_first_idle_read_can_be_repeated_by_explicit_activation(settings, port, tmp_path):
    device = Hardware()
    device.initialize(settings)
    port.failure = "timeout"
    with pytest.raises(TimeoutError):
        device.activate()
    assert not (tmp_path / "gripper.unconfirmed").exists()
    port.failure = ""
    device.activate()
    assert not device.status().fault
    device.deactivate()
    assert not port.targets


@pytest.mark.parametrize("failure", ["timeout", "disconnect", "crc"])
def test_read_failure_while_holding_still_latches(pgi, port, failure, tmp_path):
    port.registers[0x0201] = 2
    assert pgi.status().hand["grip_status_raw"] == 2
    port.failure = failure
    with pytest.raises((ModbusError, OSError)):
        pgi.status()
    port.failure = ""
    assert pgi.status().fault
    assert (tmp_path / "gripper.unconfirmed").exists()
    with pytest.raises(Unavailable):
        pgi.move(0.0416)
    assert not port.targets


def test_definite_rejection_is_not_automatically_retried(pgi, port, tmp_path):
    port.failure = "reject"
    with pytest.raises(CommandRejected):
        pgi.move(CLOSE_WIDTH_M)
    assert not (tmp_path / "pending").exists()
    assert port.targets == [480]


def test_cancellation_at_write_boundary(pgi, port, tmp_path):
    context = Mock()
    context.invocation_metadata.return_value = ()
    context.is_active.side_effect = [True, False]
    with pytest.raises(MotionRejected):
        pgi.move(CLOSE_WIDTH_M, context)
    assert not (tmp_path / "pending").exists()
    assert not port.targets


def test_cancellation_during_transmission_preserves_lockout(pgi, port):
    context = Mock()
    context.invocation_metadata.return_value = ()
    context.is_active.return_value = True
    port.on_write = lambda _: setattr(context.is_active, "return_value", False)
    with pytest.raises(Unavailable):
        pgi.move(CLOSE_WIDTH_M, context)
    assert pgi.status().fault
    assert port.targets == [480]


def test_failed_stop_never_reports_success(pgi, port, tmp_path):
    port.failure = "timeout"
    for _ in range(2):
        with pytest.raises(Unavailable, match="unconfirmed"):
            pgi.deactivate()
    assert (tmp_path / "gripper.unconfirmed").exists()
    assert not port.targets
    port.close.assert_called_once()


def test_shutdown_with_contact_never_opens(pgi, port):
    port.registers.update({0x0201: 2, 0x0103: 485})
    pgi.deactivate()
    assert not port.targets
    port.close.assert_called_once()


def test_stalled_jaws_expire_without_new_writes(pgi, port, tmp_path):
    port.on_write = lambda _: port.registers.update({0x0201: 0})
    started = time.monotonic()
    pgi.move(CLOSE_WIDTH_M)
    assert pgi.status().hand["grip_status_raw"] == 0
    settled(pgi)
    assert 4.9 < time.monotonic() - started < 7
    assert pgi.status().fault and (tmp_path / "pending").exists()
    assert port.targets == [480]


def test_shutdown_during_dispatch_finishes_after_caller_deadline(pgi, port, tmp_path):
    submitted, release, closed = threading.Event(), threading.Event(), threading.Event()

    def pause(target):
        submitted.set()
        assert release.wait(3)
        port.arrive(target)

    port.close.side_effect = closed.set
    port.on_write = pause
    with ThreadPoolExecutor(1) as pool:
        command = pool.submit(pgi.move, CLOSE_WIDTH_M)
        try:
            assert submitted.wait(3)
            with pytest.raises(Unavailable, match="deadline"):
                pgi.deactivate(timeout_s=0)
            assert not closed.is_set()
        finally:
            release.set()
        with pytest.raises(Unavailable, match="Canceled"):
            command.result(timeout=3)
    assert closed.wait(3)
    pgi.deactivate()
    assert port.targets == [480] and (tmp_path / "pending").exists()
    port.close.assert_called_once()


def test_no_release_or_extra_step_when_feedback_fails_after_ack(pgi, port, tmp_path):
    def lose_feedback(address):
        if port.targets and address == 0x0200:
            port.failure = "crc"

    port.on_read = lose_feedback
    pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    port.on_read = lambda address: None
    port.failure = ""
    assert pgi.status().fault
    assert not pgi.status().fault
    assert not (tmp_path / "pending").exists()
    assert port.targets == [480]


@pytest.mark.parametrize("positions", [(492, 494, 490), (481, 479)])
def test_entire_contact_window_must_be_consistent(pgi, port, positions):
    sequence = iter(positions)
    port.on_write = lambda _: port.registers.update({0x0201: 2})

    def change(address):
        if address == 0x0202 and port.targets:
            port.registers[address] = next(sequence, positions[-1])

    port.on_read = change
    pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    assert pgi.status().fault
    assert port.targets == [480]


@pytest.mark.parametrize("action", ["read", "preflight", "shutdown"])
def test_uncommanded_contact_loss_after_confirmation(pgi, port, tmp_path, action):
    port.on_write = lambda _: port.registers.update({0x0201: 2, 0x0202: 492})
    pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    assert not (tmp_path / "pending").exists()
    port.arrive(480)
    if action == "read":
        assert pgi.status().fault
    elif action == "preflight":
        with pytest.raises(MotionRejected):
            pgi.move(0.0368)
    else:
        pgi.deactivate()
    assert not (tmp_path / "gripper.unconfirmed").exists()
    assert port.targets == [480]


@pytest.mark.parametrize("recovered", [1, 2])
def test_drop_report_is_not_a_permanent_opening_veto(pgi, port, tmp_path, recovered):
    port.registers[0x0201] = 2
    assert not pgi.status().fault
    port.registers[0x0201] = 3
    assert pgi.status().fault
    with pytest.raises(MotionRejected):
        pgi.move(.0416)
    assert not port.targets and not (tmp_path / "gripper.unconfirmed").exists()
    port.registers[0x0201] = recovered
    pgi.move(.0416)
    settled(pgi)
    assert port.targets == [520] and not pgi.status().fault


def test_confirmed_contact_can_only_clear_by_explicit_opening(pgi, port):
    port.on_write = lambda _: port.registers.update({0x0201: 2, 0x0202: 492})
    pgi.move(CLOSE_WIDTH_M)
    settled(pgi)
    port.on_write = port.arrive
    pgi.move(0.04096)
    settled(pgi)
    assert not pgi.status().fault
    assert port.targets == [480, 512]


def test_reject_previous_session_before_dispatch(pgi, port):
    previous = pgi.session()
    pgi.deactivate()
    pgi.activate()
    assert pgi.session() != previous
    context = Mock()
    context.invocation_metadata.return_value = (("x-robonix-gripper-session", previous),)
    with pytest.raises(Unavailable, match="session"):
        pgi.move(CLOSE_WIDTH_M, context)
    assert not port.targets


def test_revoke_during_preflight_blocks_write(pgi, port, settings):
    port.on_read = lambda _: Path(settings["calibration_config"]).chmod(0o666)
    with pytest.raises((MotionRejected, ValueError, Unavailable)):
        pgi.move(CLOSE_WIDTH_M)
    assert not port.targets


def test_reactivation_while_decoding_standalone_target(pgi, port, monkeypatch):
    def decode(_width_m, _settings):
        pgi.deactivate()
        pgi.activate()
        return 480

    monkeypatch.setattr(hardware, "target_from_width", decode)
    with pytest.raises(Unavailable, match="session"):
        pgi.move(CLOSE_WIDTH_M)
    assert not port.targets


@pytest.mark.parametrize("change", ["exit", "restart", "config", "missing-lock"])
def test_peer_changed_during_pgi_write_preparation(pgi, port, tmp_path, change, monkeypatch):
    peer = Guard(tmp_path, "arm")
    digest = pgi._installation.digest
    peer.publish_session("initial", digest)
    context = Mock()
    context.invocation_metadata.return_value = (
        ("x-robonix-gripper-session", pgi.session()),
        ("x-robonix-arm-session", "initial"),
        ("x-robonix-config-sha256", digest),
    )
    mark = pgi._guard.mark_pending

    def change_peer():
        mark()
        if change == "config":
            peer.publish_session("initial", "other")
            return
        peer.close()
        if change == "missing-lock":
            (tmp_path / "arm.lock").unlink()
        elif change == "restart":
            with pytest.raises(Busy):
                Guard(tmp_path, "arm")

    monkeypatch.setattr(pgi._guard, "mark_pending", change_peer)
    try:
        message = "session record" if change == "missing-lock" else "Peer session"
        with pytest.raises(Unavailable, match=message):
            pgi.move(CLOSE_WIDTH_M, context)
        assert not port.targets
        assert not pgi.status().fault
        assert not (tmp_path / "pending").exists()
    finally:
        peer.close()


@pytest.mark.parametrize("active", [True, False])
def test_contact_interlock_uses_live_peer_lock(pgi, port, tmp_path, active):
    with closing(Guard(tmp_path)) as peer:
        if not active:
            peer.close()
        port.registers[0x0201] = 3
        assert pgi.status().fault and pgi._guard.pending() is active
        port.registers[0x0201] = 1
        assert not pgi.status().fault and not pgi._guard.pending()


def test_independent_arm_can_interlock_without_dobot(settings, port):
    path = Path(settings["calibration_config"])
    path.write_text('{"motion_enabled": true}')
    peer = Guard(settings["operation_dir"], "arm")
    gripper = Hardware()
    gripper.initialize(settings)
    gripper.activate()
    try:
        with peer.operation(), pytest.raises(Busy):
            gripper.move(CLOSE_WIDTH_M)
        assert not port.targets
        gripper.move(CLOSE_WIDTH_M)
        settled(gripper)
        assert port.targets == [480]
        path.write_text('{"motion_enabled": false}')
        with pytest.raises(ValueError, match="changed"):
            gripper.move(0.0368)
        assert port.targets == [480]
    finally:
        peer.close()
        gripper.deactivate()

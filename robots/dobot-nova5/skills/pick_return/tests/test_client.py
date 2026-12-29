# SPDX-License-Identifier: MulanPSL-2.0
import fcntl
import time
from unittest.mock import Mock

import dh_pgi_pb2
import dobot_nova_pb2
import pytest
from handeye.workflow import read_json, save_json
from robonix_device_guard import Busy, Guard, Unavailable

from pick_return import driver, session
from pick_return.client import ARM_STATUS, HardwareClient, PGI_STATUS


def reading():
    message = dh_pgi_pb2.GetStatus_Response(
        session_id="pgi", hand=dh_pgi_pb2.PGIState(
            initialization_raw=1, grip_status_raw=1, position_raw=1000,
            force_setpoint_percent=20, speed_setpoint_percent=1, target_position_raw=1000,
        )
    )
    message.stamp.sec, message.stamp.nanosec = divmod(time.time_ns(), 10**9)
    return message


@pytest.mark.parametrize("field,value", [
    ("session_id", ""), ("session_id", "another"), ("fault", "unknown outcome"),
    ("grip_status_raw", 3), ("initialization_raw", 0), ("io_mode_raw", 1),
    ("position_raw", 1001), ("target_position_raw", -1), ("target_position_raw", 990),
    ("force_setpoint_percent", 21), ("speed_setpoint_percent", 2),
    ("stamp", -5), ("stamp", 5), ("stamp", 0),
])
def test_faults_reject_feedback_and_record_failure(installation, field, value):
    with pytest.raises(RuntimeError, match="PGI|lockout"):
        with session.action_state(installation, "pick") as (state, settings, guard):
            with HardwareClient(installation, settings, state["task_id"], guard) as client:
                response = reading()
                stub = client.stubs[PGI_STATUS] = Mock()
                stub.GetStatus.return_value = response
                client.hand_status()
                if field == "stamp":
                    response.stamp.sec += value
                else:
                    response = reading()
                    setattr(response if hasattr(response, field) else response.hand, field, value)
                    stub.GetStatus.return_value = response
                client.hand_status()
    assert stub.GetStatus.call_args.args[0].session_id == "pgi"
    assert session.read(session.state_path(installation))["phase"] == "FAILED"
    assert (installation.parent / "operations/owner").is_file()


@pytest.fixture
def spawn(installation, monkeypatch):
    monkeypatch.setattr(driver, "_config", installation)
    monkeypatch.setattr(driver, "_active", False)
    monkeypatch.setattr(driver, "_run", None)
    spawn = Mock()
    monkeypatch.setattr(driver.skill, "spawn", spawn)
    return spawn


@pytest.mark.parametrize("action", ["pick", "place", "home"])
def test_action_uses_calibration_without_a_report(installation, spawn, action):
    assert not (installation.parent / "calibrations/validation.json").exists()
    assert isinstance(driver.activate(), driver.Ok)
    journal = session.state_path(installation)
    phase = "HOLDING" if action == "place" else "FAILED"
    session.write(journal, {"phase": phase})
    driver.start_action(action)
    spawn.assert_called_once()


@pytest.mark.parametrize("action", ["pick", "place", "home"])
def test_calibration_change_blocks_each_action_before_spawn(installation, spawn, action):
    assert isinstance(driver.activate(), driver.Ok)
    journal = session.state_path(installation)
    phase = "HOLDING" if action == "place" else "FAILED"
    session.write(journal, {"phase": phase})
    path = installation.parent / "plane.json"
    save_json(path, dict(read_json(path), revision=2))
    with pytest.raises(RuntimeError, match="Reactivate"):
        driver.start_action(action)
    spawn.assert_not_called()
    assert session.read(journal)["phase"] == phase
    assert not (installation.parent / "operations/owner").exists()
    assert driver._run is None


@pytest.mark.parametrize("file,key,value", [
    ("settings", "allowed_xy_mm", [[550, 700], [-120, 80]]),
    ("settings", "home_flange_mm_deg", [510, -30, 373, 180, 0, 180]),
    ("settings", "home_flange_mm_deg", [640, -30, 424, 180, 0, 180]),
    ("config", "motion.enabled", False),
    ("config", "tcp.measured_and_verified", False),
    ("config", "motion.workspace_max_mm", [629, 0, 620]),
    ("config", "validation.handeye_translation_rms_mm", .1),
    ("config", "validation.intrinsics_max_rms_px", .01),
    ("hand", "quality_passed", False),
    ("plane", "handeye_sha256", "stale"),
])
def test_inconsistent_setup_blocks_pick(installation, spawn, file, key, value):
    assert isinstance(driver.activate(), driver.Ok)
    path = installation.parent / (file + ".json")
    data = read_json(path)
    section, _, field = key.rpartition(".")
    (data[section] if section else data)[field] = value
    save_json(path, data)
    with pytest.raises(RuntimeError, match="Cannot verify Nova5 setup"):
        driver.start_action("pick")
    spawn.assert_not_called()


@pytest.mark.parametrize("file", ["settings.json", "config.json", "plane.json", "k.json", "hand.json"])
def test_change_during_action_prevents_command(installation, file):
    with pytest.raises(RuntimeError, match="changed"):
        with session.action_state(installation, "pick") as (state, settings, guard):
            with HardwareClient(installation, settings, state["task_id"], guard) as client:
                client.before_command()
                path = installation.parent / file
                save_json(path, dict(read_json(path), revision=1))
                client.before_command()


@pytest.mark.parametrize("marker", ["pending", "arm.unconfirmed", "gripper.unconfirmed", "owner"])
def test_never_replace_an_existing_owner_or_pending_operation(installation, marker):
    path = installation.parent / "operations" / marker
    path.write_text("other")
    path.chmod(0o600)
    with path.open("rb") as peer:
        fcntl.flock(peer, fcntl.LOCK_EX)
        with pytest.raises((Busy, Unavailable)), session.action_state(installation, "pick"):
            pytest.fail("Action should not start")
    assert path.read_text() == "other"
    assert not session.state_path(installation).exists()


def test_home_without_vision_data_still_guards_table_geometry(installation, spawn):
    path = installation.parent / "config.json"
    config = read_json(path)
    config.pop("board", None)
    config.pop("camera", None)
    for key in ("intrinsics", "handeye"):
        (installation.parent / config["files"].pop(key)).unlink()
    save_json(path, config)
    assert isinstance(driver.activate(), driver.Ok)
    with pytest.raises(RuntimeError, match="Cannot (read|verify)"):
        driver.start_action("pick")
    driver.start_action("home")
    spawn.assert_called_once()
    settings = read_json(installation)
    guard = Mock()
    with HardwareClient(installation, settings, "test", guard, vision=False) as client:
        client.before_command()
        plane = installation.parent / "plane.json"
        save_json(plane, dict(read_json(plane), revision=2))
        with pytest.raises(RuntimeError, match="changed"):
            client.before_command()


def test_pgi_readback_uses_the_shared_deployment(installation):
    path = installation.parent / "config.json"
    save_json(path, dict(read_json(path), gripper={"force_setpoint_percent": 30, "speed_setpoint_percent": 5}))
    with HardwareClient(installation, read_json(installation), "test", Mock()) as client:
        stub = client.stubs[PGI_STATUS] = Mock()
        response = reading()
        response.hand.force_setpoint_percent = 30
        response.hand.speed_setpoint_percent = 5
        stub.GetStatus.return_value = response
        assert client.hand_status()["configuration"]["speed_setpoint_percent"] == 5
        stub.GetStatus.return_value = reading()
        with pytest.raises(RuntimeError, match="PGI"):
            client.hand_status()


def test_contact_fault_keeps_the_raw_readback(installation):
    with HardwareClient(installation, read_json(installation), "test", Mock()) as client:
        stub = client.stubs[PGI_STATUS] = Mock()
        response = reading()
        response.hand.target_position_raw = 448
        response.hand.position_raw = 451
        response.hand.grip_status_raw = 3
        response.fault = "PGI reports dropped object"
        stub.GetStatus.return_value = response
        with pytest.raises(RuntimeError, match="target_position_raw=448 position_raw=451 grip_status_raw=3"):
            client.hand_status()
        stub.GetStatus.assert_called_once()


def test_observer_owns_lock_after_ack(installation):
    with session.action_state(installation, "pick") as (state, settings, guard):
        with HardwareClient(installation, settings, state["task_id"], guard) as client:
            device = Guard(settings["operation_dir"], "gripper")
            try:
                with device.operation():
                    with pytest.raises(RuntimeError, match="still in progress"):
                        client.wait_idle(time.monotonic() + .03)
                client.wait_idle(time.monotonic() + .5)
            finally:
                device.close()


def test_owner_change_blocks_next_step_and_survives_failure(installation):
    owner = installation.parent / "operations/owner"
    with pytest.raises(Unavailable, match="owner changed"):
        with session.action_state(installation, "pick") as (state, settings, guard):
            with HardwareClient(installation, settings, state["task_id"], guard) as client:
                owner.write_text("other")
                client.before_command()
    assert owner.read_text() == "other"
    assert session.read(session.state_path(installation))["phase"] == "FAILED"


def test_reject_public_artifacts_and_ignore_predictable_symlink(installation):
    journal = session.state_path(installation)
    journal.parent.mkdir(mode=0o700)
    journal.parent.chmod(0o755)
    with pytest.raises(ValueError, match="0700"):
        session.read(journal)
    journal.parent.chmod(0o700)
    journal.with_suffix(".tmp").symlink_to(installation)
    before = installation.read_bytes()
    session.write(journal, {"phase": "EMPTY"})
    assert installation.read_bytes() == before


@pytest.mark.parametrize("installation", [True], indirect=True)
def test_stop_uses_arm_limits_and_keeps_session_checks(installation):
    with session.action_state(installation, "pick") as (state, settings, guard):
        with HardwareClient(installation, settings, state["task_id"], guard) as client:
            stub = client.stubs[ARM_STATUS] = Mock()
            reply = dobot_nova_pb2.GetStatus_Response(session_id="arm")
            row = reply.arm_samples.add(mode=5, enabled=True, capture_idle=True, received_at=1.)
            stub.GetStatus.return_value = reply
            client.capture_feedback()
            row.received_at = 1.3
            with pytest.raises(ValueError, match="speed limits"):
                client.capture_feedback(0)
            assert not client.capture_feedback(0, for_stop=True)[0]["state"]["stationary"]
            row.tcp_linear_mm_s.extend([.48, 0., 0.])
            row.joint_speed_deg_s.extend([0.] * 6)
            client.capture_feedback()
            for i in range(1, 7):
                row.received_at = 1.3 + i * .08
                assert not client.capture_feedback(0)[0]["state"]["stationary"]
            reply.session_id = "restarted"
            with pytest.raises(ValueError, match="session changed"):
                client.capture_feedback(0, for_stop=True)


def test_expired_observation_prevents_dispatch(installation):
    with session.action_state(installation, "pick") as (state, settings, guard):
        with HardwareClient(installation, settings, state["task_id"], guard) as client:
            client.before_command()
            client.view_deadline = time.monotonic() - .01
            with pytest.raises(ValueError, match="expired"):
                client.before_command()


def test_writable_settings_block_action(installation):
    installation.chmod(0o666)
    with pytest.raises(ValueError, match="trusted"), session.action_state(installation, "pick"):
        pytest.fail("Untrusted settings were accepted")
    assert not (installation.parent / "operations/owner").exists()

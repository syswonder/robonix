# SPDX-License-Identifier: MulanPSL-2.0
from concurrent.futures import ThreadPoolExecutor
from pathlib import Path
import threading
from unittest.mock import Mock

import numpy as np
import pytest
from handeye.robot import RobotError
from handeye.workflow import read_json, save_json
from simulated_dobot import Vector

from dobot_nova.guard import Busy, Unavailable
from dobot_nova.hardware import Cancelled, Hardware

TARGET = ([.6, -.02, .086], [1, 0, 0, 0])


@pytest.mark.parametrize("code", [None, False, 0, -96, 162, 417, -351, 161.0])
def test_unexpected_controller_rejected_before_motion(settings, controller, code):
    path = Path(settings["calibration_config"])
    config = read_json(path)
    config["robot"]["compatibility_verified"] = True
    save_json(path, config)
    controller.packet.robot_type = code
    arm = Hardware()
    arm.initialize(settings)
    with pytest.raises(RobotError, match="robot type"):
        arm.activate()
    controller.motion.MovL.assert_not_called()


@pytest.mark.parametrize("expected,actual", [(161, 161), (161, -95), (162, -94)])
def test_model_check_uses_configured_unsigned_code(settings, controller, expected, actual):
    controller.packet.robot_type = actual
    arm = Hardware()
    arm.initialize(dict(settings, expected_robot_type=expected))
    arm.activate()
    arm.deactivate()
    controller.motion.MovL.assert_not_called()


def test_wrong_model_cannot_be_hidden_by_a_later_packet(arm, controller):
    controller.packet.robot_type = 162
    controller.tick()
    controller.packet.robot_type = -95
    controller.tick()
    with pytest.raises(RobotError, match="robot type"):
        arm.move_tcp(*TARGET)
    with pytest.raises(Unavailable, match="Stop verification failed: .*robot type"):
        arm.deactivate()
    controller.motion.MovL.assert_not_called()


@pytest.mark.parametrize("fault", ["transient", "sustained", "drift", "missing", "late_speed"])
def test_normal_motion_does_not_require_a_pose_window(settings, controller, fault):
    path = Path(settings["calibration_config"])
    config = read_json(path)
    config["robot"]["pose_stability"] = True
    save_json(path, config)
    packet = controller.packet
    packet.joint_state.qd_target = [0.] * 6
    packet.tcp_speed_target = Vector([0.] * 6)
    packet.joint_state.qd_actual[2] = 0. if fault == "sustained" else .02
    arm = Hardware()
    arm.initialize(settings)
    arm.activate()
    started = controller.now
    check = arm._guard.check_command
    submissions = []

    def guard(*args):
        check(*args)
        if controller.motion.GetCurrentCommandID.called and fault == "late_speed":
            packet.tcp_speed_actual.values[2] = .22
            controller.tick()

    def ik(*args, **kwargs):
        packet.tcp_speed_actual.values[2] = .49
        if fault == "drift":
            controller.pose[0] += .02
        controller.tick(.11 if fault == "missing" else .008)
        if fault == "drift":
            controller.pose[0] -= .02
        if fault != "sustained":
            packet.tcp_speed_actual.values[2] = 0.
        controller.tick()
        return "0,{1,2,3,4,5,6},InverseKin();"

    def submit(*args, **kwargs):
        submissions.append(controller.now - started)
        return controller.move(*args, **kwargs)

    arm._guard.check_command = guard
    controller.robot_control.InverseKin.side_effect = ik
    controller.motion.MovL.side_effect = submit
    arm.move_tcp(*TARGET)
    assert submissions[0] < 1
    assert .25 <= controller.now - started - submissions[0] < 1
    controller.motion.MovL.assert_called_once()


def test_shutdown_uses_current_joint_speed_after_normal_arrival(settings, controller, monkeypatch):
    path = Path(settings["calibration_config"])
    config = read_json(path)
    config["robot"]["pose_stability"] = True
    save_json(path, config)
    packet = controller.packet
    packet.joint_state.qd_target = [0.] * 6
    packet.tcp_speed_target = Vector([0.] * 6)
    packet.joint_state.qd_actual[2] = .02
    tick = controller.tick

    shutdown = False

    def noisy_tick(seconds=.004):
        spike = packet.timestamp % 32 == 0
        packet.joint_state.qd_actual[0] = -.2 if shutdown else (-.085 if spike else .01)
        packet.tcp_speed_actual.values[2] = .49 if shutdown else (.14 if spike else -.01)
        tick(seconds)

    def sleep(seconds):
        # Feedback keeps arriving while the application sleeps between polls.
        while seconds > .008:
            noisy_tick(.008)
            seconds -= .008
        noisy_tick(seconds)

    controller.tick = noisy_tick
    monkeypatch.setattr("handeye.robot.time.sleep", sleep)
    arm = Hardware()
    arm.initialize(settings)
    arm.activate()
    arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_called_once()
    controller.robot_control.Stop.assert_not_called()
    assert not arm.status()["fault"]
    shutdown = True
    noisy_tick()
    started = controller.now
    arm.deactivate()
    assert 0 < controller.now - started < 1
    assert packet.tcp_speed_actual.values[2] == .49
    assert packet.joint_state.qd_actual[0] == -.2
    assert not (path.parent / "arm.unconfirmed").exists()
    controller.robot_control.Stop.assert_not_called()


@pytest.mark.parametrize("field,value", [
    ("running_status", 1), ("current_command_id", None), ("pause_cmd_flag", 1),
    ("robot_mode", 6), ("robot_mode", 8), ("collision_state", 1),
])
def test_stop_rejects_nonidle_feedback(arm, controller, tmp_path, field, value):
    setattr(controller.packet, field, value)
    controller.tick()
    with pytest.raises(Unavailable, match="Stop verification"):
        arm.deactivate()
    assert (tmp_path / "arm.unconfirmed").exists()
    controller.robot_control.Stop.assert_not_called()


def test_stop_accepts_deceleration_within_five_seconds(arm, controller, monkeypatch):
    started = controller.now

    def sleep(seconds):
        controller.packet.joint_state.qd_actual[5] = -.5 if controller.now - started < 3 else .499
        controller.tick(seconds)

    monkeypatch.setattr("dobot_nova.hardware.time.sleep", sleep)
    arm.deactivate()
    assert 3 <= controller.now - started < 5


@pytest.mark.parametrize("field,value", [("drag_status", 1), ("jog_status", 1), ("load", 2.)])
def test_idle_motion_uses_mode_and_measured_speed(arm, controller, field, value):
    setattr(controller.packet, field, value)
    controller.tick()
    arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_called_once()
    arm.deactivate()


@pytest.mark.parametrize("queued,program", [(1, 0.), (0, 1.), (1, 1.)])
def test_idle_motion_and_stop_with_queue_or_script_flag(arm, controller, queued, program):
    controller.packet.run_queued_cmd = queued
    controller.packet.program_state = program
    controller.tick()
    arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_called_once()
    arm.deactivate()
    controller.robot_control.Stop.assert_not_called()


@pytest.mark.parametrize("field,value", [
    ("pause_cmd_flag", 1), ("robot_mode", 6), ("running_status", 1),
    ("robot_mode", 7), ("robot_mode", 8),
])
def test_activation_allows_feedback_before_motion_is_ready(settings, controller, field, value):
    arm = Hardware()
    arm.initialize(settings)
    original = getattr(controller.packet, field)
    setattr(controller.packet, field, value)
    arm.activate()
    try:
        assert arm.status()["arm_samples"]
        controller.robot_control.RobotMode.assert_not_called()
        controller.robot_control.GetPose.assert_not_called()
        with pytest.raises((RobotError, ValueError), match="idle"):
            arm.move_tcp(*TARGET)
        controller.motion.MovL.assert_not_called()
    finally:
        setattr(controller.packet, field, original)
        controller.tick()
        arm.deactivate()


def test_activation_and_feedback_do_not_write(arm, controller):
    before = controller.robot_control.GetPose.call_count
    xyz, quaternion = arm.tcp_sample()
    np.testing.assert_allclose(xyz, [.6299, -.02, .086])
    np.testing.assert_allclose(quaternion, [1, 0, 0, 0], atol=1e-9)
    controller.packet.joint_state.qd_actual[2] = 90
    controller.tick()
    positions, speeds, stamp = arm.joint_sample()
    assert positions == pytest.approx(np.deg2rad([1, 2, 3, 4, 5, 6]))
    assert speeds[2] == pytest.approx(np.pi / 2)
    assert stamp == controller.now
    assert controller.robot_control.GetPose.call_count == before
    controller.motion.MovL.assert_not_called()
    controller.robot_control.Stop.assert_not_called()


def test_history_is_continuous_and_scoped_to_activation(arm, controller):
    first = arm.status()
    session = first["session_id"]
    cursor = first["arm_samples"][0]["sequence"]
    assert not arm.status(cursor, session)["arm_samples"]
    controller.tick()
    controller.tick()
    rows = arm.status(cursor, session)["arm_samples"]
    assert [row["sequence"] for row in rows] == [cursor + 1, cursor + 2]
    with pytest.raises(ValueError):
        arm.status(cursor)
    arm.deactivate()
    controller.Disconnect.assert_called_once()
    with pytest.raises(Unavailable):
        arm.status()
    arm.activate()
    with pytest.raises(ValueError):
        arm.status(cursor, session)


def test_bad_packet_cannot_hide_between_good_samples(arm, controller):
    first = arm.status()
    cursor = first["arm_samples"][0]["sequence"]
    controller.packet.tool_coordinate = 1
    controller.tick()
    with pytest.raises(RobotError):
        arm.joint_sample()
    controller.packet.tool_coordinate = 0
    controller.tick()
    with pytest.raises(RobotError, match="Invalid capture"):
        arm.status(cursor, first["session_id"])
    for _ in range(2048):
        controller.tick()
    with pytest.raises(RobotError, match="overflow"):
        arm.status(cursor, first["session_id"])
    controller.now += 1.49
    arm.status()
    controller.now += .02
    for read in (arm.status, arm.tcp_sample, arm.joint_sample):
        with pytest.raises(RobotError, match="fresh"):
            read()


@pytest.mark.parametrize("where", ["initial", "ik", "pending", "queue", "session", "arrival", "pose", "final"])
def test_tcp_speed_is_not_a_normal_motion_gate(arm, controller, tmp_path, where):
    def spike():
        controller.packet.tcp_speed_actual.values[2] = .21
        controller.tick()
        controller.packet.tcp_speed_actual.values[2] = 0
        controller.tick()

    def ik(*args, **kwargs):
        if where == "ik":
            spike()
        return "0,{1,2,3,4,5,6},InverseKin();"

    def queue():
        if controller.motion.GetCurrentCommandID.call_count == {"queue": 1, "final": 3}.get(where):
            spike()
        return controller.queue()

    if where == "initial":
        controller.packet.tcp_speed_actual.values[2] = -.21
        controller.tick()
    if where == "pending":
        mark = arm._guard.mark_pending

        def mark_pending():
            mark()
            spike()
        arm._guard.mark_pending = mark_pending
    if where == "session":
        check = arm._guard.check_command

        def check_command(*args):
            check(*args)
            if controller.motion.GetCurrentCommandID.called:
                spike()
        arm._guard.check_command = check_command
    if where == "pose":
        def pose(**kwargs):
            if controller.motion.MovL.called:
                spike()
            return controller.get_pose(**kwargs)
        controller.robot_control.GetPose.side_effect = pose
    if where == "arrival":
        def arrive(*args, **kwargs):
            controller.packet.joint_state.qd_actual[1] = -.06
            return controller.move(*args, **kwargs)
        controller.motion.MovL.side_effect = arrive
    controller.robot_control.InverseKin.side_effect = ik
    controller.motion.GetCurrentCommandID.side_effect = queue
    arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_called_once()
    controller.robot_control.Stop.assert_not_called()
    assert not arm.status()["fault"]
    assert not (tmp_path / "pending").exists()
    controller.packet.tcp_speed_actual.values[2] = 0.
    controller.packet.joint_state.qd_actual[1] = 0.
    controller.tick()


@pytest.mark.parametrize("speed", [-.5, .5, .51])
def test_joint_speed_must_be_below_half_a_degree_before_dispatch(arm, controller, speed):
    controller.packet.joint_state.qd_actual[1] = speed
    controller.tick()
    started = controller.now
    with pytest.raises(RobotError, match="Timed out waiting for joint speeds"):
        arm.move_tcp(*TARGET)
    assert 3 <= controller.now - started < 3.5
    controller.motion.MovL.assert_not_called()
    controller.packet.joint_state.qd_actual[1] = 0.
    controller.tick()


def test_normal_motion_uses_actual_joint_speed_only(arm, controller):
    packet = controller.packet
    packet.joint_state.qd_actual[0] = -.499
    packet.joint_state.qd_target = [2.] * 6
    packet.tcp_speed_actual = Vector([1.] * 6)
    packet.tcp_speed_target = Vector([5.] * 6)
    controller.tick()
    arm.move_tcp(*TARGET)
    assert controller.robot_control.GetPose.call_count == 3
    packet.joint_state.qd_actual[0] = 0.
    packet.joint_state.qd_target = [0.] * 6
    packet.tcp_speed_actual = Vector([0.] * 6)
    packet.tcp_speed_target = Vector([0.] * 6)
    controller.tick()


def test_arrival_uses_command_identity_instead_of_receipt_times(arm, controller, monkeypatch):
    status = arm._robot.status
    polls = 0
    received = controller.now

    def delayed_status():
        nonlocal polls
        state = status()
        if controller.motion.MovL.called:
            polls += 1
            if polls <= 10:
                state["current_command_id"] -= 1
            else:
                state["feedback_received_at"] = received
        return state

    monkeypatch.setattr(arm._robot, "status", delayed_status)
    arm.move_tcp(*TARGET)
    assert polls == 13
    assert controller.robot_control.GetPose.call_count == 3


def test_joint_speed_excursion_resets_arrival_count(arm, controller):
    injected = False

    def queue():
        nonlocal injected
        over = controller.robot_control.GetPose.call_count == 2 and not injected
        controller.packet.joint_state.qd_actual[0] = .5 if over else 0.
        injected |= over
        return controller.queue()

    controller.motion.GetCurrentCommandID.side_effect = queue
    arm.move_tcp(*TARGET)
    assert injected
    assert controller.robot_control.GetPose.call_count == 5
    controller.motion.MovL.assert_called_once()


def test_cancellation_during_final_queue_check_blocks_success(arm, controller, tmp_path):
    context = Mock()
    context.invocation_metadata.return_value = ()

    def queue():
        if controller.motion.GetCurrentCommandID.call_count == 3:
            context.add_callback.call_args.args[0]()
        return controller.queue()

    controller.motion.GetCurrentCommandID.side_effect = queue
    with pytest.raises(RobotError, match="cancel"):
        arm.move_tcp(*TARGET, context)
    controller.motion.MovL.assert_called_once()
    controller.robot_control.Stop.assert_called_once()
    assert (tmp_path / "pending").exists()


def test_stop_rejects_idle_packet_over_speed_limit(arm, controller, tmp_path):
    controller.packet.joint_state.qd_actual[4] = -.5
    controller.tick()
    with pytest.raises(Unavailable, match="stationary"):
        arm.deactivate()
    assert (tmp_path / "arm.unconfirmed").exists()
    controller.robot_control.Stop.assert_not_called()


def test_motion_is_opt_in(settings, controller):
    settings.pop("motion_enabled")
    path = Path(settings["calibration_config"])
    config = read_json(path)
    del config["motion"]
    save_json(path, config)
    hardware = Hardware()
    hardware.initialize(settings)
    controller.Connect.assert_not_called()
    hardware.activate()
    controller.packet.tcp_speed_actual.values[0] = .14
    controller.tick()
    assert not hardware.status()["arm_samples"][-1]["state"]["stationary"]
    controller._feedback_conn.connect.assert_called_once()
    controller.Connect.assert_not_called()
    controller.robot_control.GetPose.assert_not_called()
    with pytest.raises(Unavailable, match="disabled"):
        hardware.move_tcp(*TARGET)
    controller.motion.MovL.assert_not_called()
    hardware.deactivate()
    controller._feedback_conn.disconnect.assert_called_once()
    assert not (path.parent / "arm.unconfirmed").exists()


def test_minimum_speed_rejects_travel_beyond_timeout_before_dispatch(settings, controller, tmp_path):
    path = Path(settings["calibration_config"])
    config = read_json(path)
    config["motion"]["speed_mm_s"] = 1
    save_json(path, config)
    arm = Hardware()
    arm.initialize(settings)
    arm.activate()
    try:
        with pytest.raises(ValueError, match="motion timeout"):
            arm.move_tcp([.5, -.02, .086], TARGET[1])
        controller.motion.MovL.assert_not_called()
        assert not (tmp_path / "pending").exists()
        arm.move_tcp([.625, -.02, .086], TARGET[1])
        assert controller.motion.MovL.call_args.kwargs["speed"] == 1
    finally:
        arm.deactivate()


def test_configured_timeout_controls_preflight_and_arrival(settings, controller, monkeypatch):
    path = Path(settings["calibration_config"])
    config = read_json(path)
    config["motion"].update(speed_mm_s=1, timeout_s=100)
    save_json(path, config)
    arm = Hardware()
    arm.initialize(dict(settings, move_timeout_s=45))
    arm.activate()
    try:
        dispatch = Mock(wraps=arm._robot.move_flange)
        monkeypatch.setattr(arm._robot, "move_flange", dispatch)
        with pytest.raises(ValueError, match="motion timeout"):
            arm.move_tcp([.584, -.02, .086], TARGET[1])
        controller.motion.MovL.assert_not_called()
        arm.move_tcp([.59, -.02, .086], TARGET[1])
        assert dispatch.call_args.kwargs["timeout_s"] == 45
        controller.motion.MovL.assert_called_once()
    finally:
        arm.deactivate()


def test_move_checks_ik_and_arrival(arm, controller, tmp_path):
    def arrival_pose(**kwargs):
        controller.motion.MovL.assert_called_once()
        return controller.get_pose(**kwargs)

    controller.robot_control.GetPose.side_effect = arrival_pose
    arm.move_tcp(*TARGET)
    controller.robot_control.GetPose.assert_called_with(user=0, tool=0)
    call = controller.motion.MovL.call_args
    assert call.args[0] == pytest.approx([600, -20, 260, 180, 0, 0])
    assert call.kwargs == dict(user=0, tool=0, speed=50, cp=0)
    assert controller.robot_control.InverseKin.call_args.kwargs == dict(
        user=0, tool=0, use_joint_near=1, joint_near=[1, 2, 3, 4, 5, 6])
    assert controller.motion.GetCurrentCommandID.call_count >= 3
    assert arm.tcp_sample()[0] == pytest.approx(TARGET[0])
    assert not (tmp_path / "pending").exists()


@pytest.mark.parametrize("xyz,q", [
    ([.64, -.02, .086], [1, 0, 0, 0]), ([.6, -.02, .5], [1, 0, 0, 0]),
    ([.6, -.02, .086], [0, 0, 0, 0]), ([float("nan"), 0, 0], [1, 0, 0, 0])])
def test_bad_target_never_reaches_ik(arm, controller, xyz, q):
    with pytest.raises(ValueError):
        arm.move_tcp(xyz, q)
    controller.robot_control.InverseKin.assert_not_called()
    controller.motion.MovL.assert_not_called()


@pytest.mark.parametrize("fault", ["disabled", "alarm", "collision", "frame", "ik",
                                   "joints", "drift", "queue", "stale"])
def test_preflight_failures_block_motion(arm, controller, fault):
    control = controller.robot_control
    if fault == "disabled":
        controller.packet.enable_status = False
    elif fault == "alarm":
        control.GetErrorID.return_value = "0,{[42]},GetErrorID();"
    elif fault == "collision":
        controller.packet.collision_state = 1
    elif fault == "frame":
        controller.packet.user_value[0] = 2
    elif fault == "ik":
        control.InverseKin.return_value = "0,{0,0,180,0,0,0},InverseKin();"
    elif fault == "joints":
        control.GetAngle.return_value = "0,{0,190,0,0,0,0},GetAngle();"
    elif fault == "drift":
        def drift(*args, **kwargs):
            controller.pose[0] -= 1000
            controller.tick()
            return control.InverseKin.return_value
        control.InverseKin.side_effect = drift
    elif fault == "queue":
        controller.motion.GetCurrentCommandID.side_effect = lambda: "bad reply"
    else:
        controller.now += 1.51
        controller.robot_control.RobotMode.side_effect = lambda: "0,{5},RobotMode();"
    with pytest.raises((ValueError, RobotError)):
        arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_not_called()
    if fault == "alarm":
        with pytest.raises(Unavailable, match="Stop verification"):
            arm.deactivate()


@pytest.mark.parametrize("reply", [
    "0,{1,2,3,4,5,6},GetAngle();",
    "-1,{1,2,3,4,5,6},InverseKin();",
    "0,{1,2,3,4,5},InverseKin();",
    "0,{1,2,3,4,5,NaN},InverseKin();",
])
def test_invalid_ik_reply_blocks_motion(arm, controller, reply):
    controller.robot_control.InverseKin.return_value = reply
    with pytest.raises(RobotError, match="InverseKin"):
        arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_not_called()


@pytest.mark.parametrize("field", ["q_actual", "qd_actual"])
def test_reject_nonfinite_joint_feedback(arm, controller, field):
    getattr(controller.packet.joint_state, field)[2] = float("nan")
    controller.tick()
    with pytest.raises(RobotError):
        arm.joint_sample()


def test_busy_feedback_and_cancellation(arm, controller, tmp_path):
    sent, resume = threading.Event(), threading.Event()
    context = Mock()
    context.invocation_metadata.return_value = ()
    context.is_active.return_value = True

    def pause(*args, **kwargs):
        assert (tmp_path / "pending").exists()
        sent.set()
        assert resume.wait(3)
        return controller.move(*args, **kwargs)

    controller.motion.MovL.side_effect = pause
    with ThreadPoolExecutor(1) as pool:
        future = pool.submit(arm.move_tcp, *TARGET, context)
        try:
            assert sent.wait(3)
            assert arm.status()["busy"]
            assert arm.tcp_sample()[0][0] == pytest.approx(.6299)
            with pytest.raises(Busy):
                arm.move_tcp(*TARGET)
            context.add_callback.call_args.args[0]()
        finally:
            resume.set()
        with pytest.raises(RobotError, match="cancel"):
            future.result(timeout=3)
    controller.robot_control.Stop.assert_called_once()
    assert arm.status()["fault"]
    assert (tmp_path / "pending").exists()
    with pytest.raises(Unavailable):
        arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_called_once()
    assert (tmp_path / "arm.unconfirmed").exists()
    with pytest.raises(Unavailable, match="Stop verification"):
        arm.deactivate()


def test_failed_queue_query_rechecks_current_state_on_new_request(arm, controller, tmp_path):
    session = arm.session()
    controller.motion.GetCurrentCommandID.side_effect = TimeoutError("queue query lost")
    with pytest.raises(TimeoutError, match="queue query lost"):
        arm.move_tcp(*TARGET)
    controller.motion.GetCurrentCommandID.side_effect = controller.queue
    assert not arm.status()["fault"]
    assert not (tmp_path / "pending").exists()
    controller.robot_control.GetErrorID.return_value = "0,{[42]},GetErrorID();"
    with pytest.raises(RobotError, match="idle"):
        arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_not_called()
    controller.robot_control.Stop.assert_not_called()
    controller.robot_control.GetErrorID.return_value = "0,{[]},GetErrorID();"
    arm.move_tcp(*TARGET, session=session)
    controller.motion.MovL.assert_called_once()


def test_cancelled_stream_and_late_callback(arm, controller):
    context = Mock()
    context.invocation_metadata.return_value = ()
    context.add_callback.return_value = False
    with pytest.raises(Cancelled):
        arm.move_tcp(*TARGET, context)
    controller.motion.MovL.assert_not_called()
    context.add_callback.return_value = True
    arm.move_tcp(*TARGET, context)
    old_cancel = context.add_callback.call_args.args[0]
    controller.robot_control.InverseKin.side_effect = lambda *a, **kw: (
        old_cancel() or "0,{1,2,3,4,5,6},InverseKin();")
    arm.move_tcp(*TARGET)
    assert controller.motion.MovL.call_count == 2


def test_uncertain_result_locks_out_after_restart(arm, controller, settings):
    controller.motion.MovL.side_effect = TimeoutError("No reply")
    with pytest.raises(TimeoutError):
        arm.move_tcp(*TARGET)
    controller.robot_control.Stop.assert_called_once()
    with pytest.raises(Unavailable):
        arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_called_once()
    arm.deactivate()
    other = Hardware()
    other.initialize(settings)
    other.activate()
    assert other.status()["fault"]
    with pytest.raises(Unavailable):
        other.move_tcp(*TARGET)
    controller.motion.MovL.assert_called_once()
    other.deactivate()


def test_shutdown_requires_observed_rest(arm, controller, tmp_path):
    controller.packet.running_status = 1
    controller.tick()
    with pytest.raises(Unavailable, match="Stop verification"):
        arm.deactivate()
    controller.Disconnect.assert_called_once()
    assert (tmp_path / "arm.unconfirmed").exists()
    with pytest.raises(Unavailable):
        arm.activate()


@pytest.mark.parametrize("running", [True, False])
def test_deactivation_during_activation(settings, controller, tmp_path, running):
    hardware = Hardware()
    hardware.initialize(settings)
    entered, release = threading.Event(), threading.Event()

    def connect():
        entered.set()
        assert release.wait(3)

    controller.Connect.side_effect = connect
    controller.packet.running_status = int(running)
    with ThreadPoolExecutor(1) as pool:
        activation = pool.submit(hardware.activate)
        try:
            assert entered.wait(3)
            with pytest.raises(Unavailable, match="deadline"):
                hardware.deactivate(timeout_s=0)
        finally:
            release.set()
        with pytest.raises((Unavailable, RobotError)):
            activation.result(timeout=3)
    if running:
        with pytest.raises(Unavailable, match="Stop verification"):
            hardware.deactivate()
        assert (tmp_path / "arm.unconfirmed").exists()
    else:
        hardware.deactivate()
    controller.Disconnect.assert_called_once()
    with pytest.raises(Unavailable):
        hardware.status()


@pytest.mark.parametrize("late_motion", ["new command", "drift", None])
def test_deactivation_cancels_current_move(arm, controller, late_motion):
    entered, release = threading.Event(), threading.Event()

    def send(*args, **kwargs):
        entered.set()
        assert release.wait(3)
        if late_motion == "new command":
            return controller.move(*args, **kwargs)
        if late_motion == "drift":
            controller.pose[0] -= 1
            controller.packet.joint_state.qd_actual[2] = .51
        return "0,{13},MovL();"

    controller.motion.MovL.side_effect = send
    with ThreadPoolExecutor(2) as pool:
        motion = pool.submit(arm.move_tcp, *TARGET)
        try:
            assert entered.wait(3)
            stopping = pool.submit(arm.deactivate)
            assert arm.wait(3)
            controller.Disconnect.assert_not_called()
        finally:
            release.set()
        with pytest.raises(RobotError, match="cancel"):
            motion.result(timeout=3)
        if late_motion:
            with pytest.raises(Unavailable, match="Stop verification"):
                stopping.result(timeout=3)
        else:
            stopping.result(timeout=3)
    controller.robot_control.Stop.assert_called_once()
    controller.Disconnect.assert_called_once()


@pytest.mark.parametrize("fault", [False, True])
def test_motion_timeout_does_not_retry(arm, controller, tmp_path, fault):
    if fault:
        def stop():
            controller.packet.pause_cmd_flag = 1
            controller.tick()
            return "0,{},Stop();"
        controller.robot_control.Stop.side_effect = stop
    controller.motion.MovL.side_effect = lambda *args, **kwargs: "0,{13},MovL();"
    with pytest.raises(RobotError, match="timed out"):
        arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_called_once()
    controller.robot_control.Stop.assert_called_once()
    assert bool(arm.status()["fault"]) == fault
    assert (tmp_path / "pending").exists() == fault
    assert (tmp_path / "arm.unconfirmed").exists() == fault
    if fault:
        assert "Stop verification" in arm.status()["fault"]
        controller.packet.pause_cmd_flag = 0
        controller.tick()
        with pytest.raises(Unavailable, match="Stop verification"):
            arm.deactivate()
    else:
        controller.motion.MovL.side_effect = controller.move
        arm.move_tcp(*TARGET)
        assert controller.motion.MovL.call_count == 2


@pytest.mark.parametrize("dx,angles,accepted", [
    (1., [0., 0., .999], True), (1.001, [0., 0., 0.], False),
    (0., [0., 0., 1.], True), (0., [0., 0., 1.001], False), (0., [.8, .8, 0.], False),
])
def test_arrival_uses_distance_and_relative_rotation(arm, controller, dx, angles, accepted):
    def offset(*args, **kwargs):
        reply = controller.move(*args, **kwargs)
        controller.pose[0] += dx
        for i, delta in enumerate(angles, 3):
            controller.pose[i] += delta
        return reply

    controller.motion.MovL.side_effect = offset
    if accepted:
        arm.move_tcp(*TARGET)
        controller.robot_control.Stop.assert_not_called()
    else:
        stop_at = []

        def stop():
            stop_at.append(controller.now)
            return "0,{},Stop();"

        controller.robot_control.Stop.side_effect = stop
        started = controller.now
        with pytest.raises(RobotError, match="arrival tolerance"):
            arm.move_tcp(*TARGET)
        controller.robot_control.Stop.assert_called_once()
        assert 2 < stop_at[0] - started < 2.5
        controller.motion.MovL.assert_called_once()
        controller.motion.MovL.side_effect = controller.move
        arm.move_tcp(*TARGET)
    assert not arm.status()["fault"]


@pytest.mark.parametrize("stop_ok", [True, False])
def test_feedback_error_requires_acknowledged_stop_and_fresh_idle(arm, controller, tmp_path, stop_ok):
    def invalid_once():
        if controller.motion.GetCurrentCommandID.call_count == 2:
            return "broken reply"
        return controller.queue()

    controller.motion.GetCurrentCommandID.side_effect = invalid_once
    if not stop_ok:
        controller.robot_control.Stop.return_value = "-1,{},Stop();"
    with pytest.raises(RobotError, match="malformed"):
        arm.move_tcp(*TARGET)
    controller.robot_control.Stop.assert_called_once()
    controller.motion.MovL.assert_called_once()
    assert (tmp_path / "pending").exists() != stop_ok
    if stop_ok:
        arm.move_tcp(*TARGET)
    else:
        with pytest.raises(Unavailable):
            arm.move_tcp(*TARGET)
        controller.motion.MovL.assert_called_once()
        assert (tmp_path / "arm.unconfirmed").exists()
        with pytest.raises(Unavailable, match="Stop verification"):
            arm.deactivate()


@pytest.mark.parametrize("persistent", [False, True])
def test_invalid_motion_packet_stops_and_rechecks_feedback(arm, controller, tmp_path, persistent):
    def corrupt(*args, **kwargs):
        reply = controller.move(*args, **kwargs)
        controller.packet.joint_state.qd_actual[2] = float("nan")
        return reply

    def stop():
        if not persistent:
            controller.packet.joint_state.qd_actual[2] = 0.
        return "0,{},Stop();"

    controller.motion.MovL.side_effect = corrupt
    controller.robot_control.Stop.side_effect = stop
    with pytest.raises(RobotError, match="joint speeds"):
        arm.move_tcp(*TARGET)
    controller.robot_control.Stop.assert_called_once()
    controller.motion.MovL.assert_called_once()
    controller.packet.joint_state.qd_actual[2] = 0.
    controller.tick()
    if persistent:
        assert (tmp_path / "arm.unconfirmed").exists()
        with pytest.raises(Unavailable):
            arm.move_tcp(*TARGET)
        with pytest.raises(Unavailable, match="Stop verification"):
            arm.deactivate()
    else:
        assert not arm.status()["fault"]
        controller.motion.MovL.side_effect = controller.move
        arm.move_tcp(*TARGET)


def test_explicit_rejection_can_be_resubmitted(arm, controller):
    controller.motion.MovL.side_effect = lambda *a, **kw: "-2,{},MovL();"
    with pytest.raises(RobotError, match="rejected"):
        arm.move_tcp(*TARGET)
    controller.robot_control.Stop.assert_not_called()
    controller.motion.MovL.side_effect = controller.move
    arm.move_tcp(*TARGET)
    assert controller.motion.MovL.call_count == 2


def test_deadline_keeps_cleanup_worker_alive(arm, controller):
    sent, resume, closed = threading.Event(), threading.Event(), threading.Event()

    def delayed_reply(*args, **kwargs):
        sent.set()
        assert resume.wait(3)
        return "0,{13},MovL();"

    controller.motion.MovL.side_effect = delayed_reply
    controller.Disconnect.side_effect = closed.set
    with ThreadPoolExecutor(1) as pool:
        future = pool.submit(arm.move_tcp, *TARGET)
        try:
            assert sent.wait(3)
            with pytest.raises(Unavailable, match="deadline"):
                arm.deactivate(timeout_s=0)
            assert not closed.is_set()
        finally:
            resume.set()
        with pytest.raises(RobotError, match="cancel"):
            future.result(timeout=3)
        assert closed.wait(3)
    arm.deactivate()
    controller.Disconnect.assert_called_once()


def test_updated_flange_outside_workspace_blocks_dispatch(arm, controller):
    def shift_after_ik(*args, **kwargs):
        controller.pose[0] = 631
        controller.tick()
        return "0,{1,2,3,4,5,6},InverseKin();"

    controller.robot_control.InverseKin.side_effect = shift_after_ik
    with pytest.raises(ValueError, match="outside workspace"):
        arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_not_called()


@pytest.mark.parametrize("change", ["contents", "permissions"])
def test_revoke_installation_after_activation(arm, settings, controller, change):
    path = Path(settings["calibration_config"])
    if change == "contents":
        path.write_text(path.read_text() + " ")
    else:
        path.chmod(0o666)
    with pytest.raises(ValueError, match="changed|trusted"):
        arm.move_tcp(*TARGET)
    controller.motion.MovL.assert_not_called()


def test_reject_previous_session_before_dispatch(arm, controller, settings):
    previous = arm.session()
    arm.deactivate()
    arm.activate()
    assert arm.session() != previous
    context = Mock()
    context.invocation_metadata.return_value = (("x-robonix-arm-session", previous),)
    with pytest.raises(Unavailable, match="session"):
        arm.move_tcp(*TARGET, context)
    controller.motion.MovL.assert_not_called()

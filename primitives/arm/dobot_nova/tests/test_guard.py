# SPDX-License-Identifier: MulanPSL-2.0
from contextlib import closing
import fcntl
import os
import subprocess
import sys
from unittest.mock import Mock

import pytest

from dobot_nova.guard import Busy, Guard, Unavailable
from dobot_nova.hardware import Hardware


def test_duplicate_arm_and_busy_device(arm, settings, tmp_path, controller):
    other = Hardware()
    other.initialize(settings)
    with pytest.raises(Busy):
        other.activate()
    controller.Connect.assert_called_once()
    with (tmp_path / "operation.lock").open("rb") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        with pytest.raises(Busy):
            arm.move_tcp([.6, -.02, .086], [1, 0, 0, 0])
        assert arm.status()["arm_samples"]
    controller.motion.MovL.assert_not_called()


def test_process_exit_leaves_lockout(tmp_path, settings, controller):
    script = """
import os, sys
from dobot_nova.guard import Guard
guard = Guard(sys.argv[1])
with guard.operation():
    guard.mark_pending()
    os._exit(17)
"""
    result = subprocess.run([sys.executable, "-B", "-c", script, str(tmp_path)],
                            cwd=os.path.dirname(os.path.dirname(__file__)), timeout=5)
    assert result.returncode == 17
    arm = Hardware()
    arm.initialize(settings)
    arm.activate()
    assert arm.status()["fault"]
    with pytest.raises(Unavailable):
        arm.move_tcp([.6, -.02, .086], [1, 0, 0, 0])
    controller.motion.MovL.assert_not_called()
    arm.deactivate()


def test_private_directory_and_regular_lock_files(tmp_path):
    tmp_path.chmod(0o755)
    with pytest.raises(ValueError):
        Guard(tmp_path)
    tmp_path.chmod(0o700)
    (tmp_path / "arm.lock").symlink_to(tmp_path / "target")
    with pytest.raises(OSError):
        Guard(tmp_path)
    assert not (tmp_path / "target").exists()


@pytest.mark.parametrize("marker", ["arm.unconfirmed", "gripper.unconfirmed", "pending"])
def test_owned_restart_uses_live_feedback(tmp_path, settings, controller, marker):
    (tmp_path / marker).touch(mode=0o600)
    arm = Hardware()
    arm.initialize(dict(settings, require_task_owner=True))
    arm.activate()
    try:
        assert not arm.status()["fault"]
        assert not arm._guard.pending()
        controller.packet.run_queued_cmd = 1
        controller.packet.program_state = 1.
        controller.packet.running_status = 1
        controller.tick()
        assert not arm.status()["arm_samples"][-1]["state"]["capture_idle"]
        with pytest.raises((ValueError, RuntimeError)):
            arm._confirm_stopped()
    finally:
        controller.packet.running_status = 0
        controller.tick()
        arm.deactivate()
    controller.motion.MovL.assert_not_called()
    controller.robot_control.Stop.assert_not_called()


def test_owned_fault_expires_with_device_process(tmp_path):
    with closing(Guard(tmp_path, "task")) as task:
        with closing(Guard(tmp_path, require_task_owner=True)) as arm:
            with arm.operation():
                arm.mark_pending()
            assert task.pending()
            arm.mark_pending(stop_failed=True)
            arm.complete()
            assert task.pending()
        assert not task.pending()


def test_competing_writer_cannot_clear_stop_failure(arm, tmp_path, settings):
    with (tmp_path / "operation.lock").open("rb") as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        marker = tmp_path / "pending"
        marker.touch(mode=0o600)
        with pytest.raises(Unavailable, match="Stop verification"):
            arm.deactivate()
        marker.unlink()
    other = Hardware()
    other.initialize(settings)
    other.activate()
    assert other.status()["fault"]
    with pytest.raises(Unavailable):
        other.move_tcp([.6, -.02, .086], [1, 0, 0, 0])
    other.deactivate()


def test_failed_peer_stop_during_queue_check_blocks_arm_write(arm, controller, tmp_path):
    def queue():
        (tmp_path / "gripper.unconfirmed").touch(mode=0o600)
        return controller.queue()

    controller.motion.GetCurrentCommandID.side_effect = queue
    with pytest.raises(Unavailable, match="stop is unconfirmed"):
        arm.move_tcp([.6, -.02, .086], [1, 0, 0, 0])
    controller.motion.MovL.assert_not_called()
    assert not (tmp_path / "pending").exists()
    assert (tmp_path / "gripper.unconfirmed").exists()


@pytest.mark.parametrize("failure", ["restarted", "offline", "different-config"])
@pytest.mark.parametrize("during_queue_check", [False, True])
def test_changed_peer_blocks_arm_write(arm, controller, tmp_path, failure, during_queue_check):
    peer = Guard(tmp_path, "gripper")
    try:
        digest = arm._installation.digest
        peer.publish_session("original", digest)
        context = Mock()
        context.invocation_metadata.return_value = (
            ("x-robonix-arm-session", arm.session()),
            ("x-robonix-gripper-session", "original"),
            ("x-robonix-config-sha256", digest),
        )

        def change_peer():
            nonlocal peer
            if failure == "offline":
                peer.close()
            elif failure == "restarted":
                peer.close()
                if during_queue_check:
                    with pytest.raises(Busy):
                        Guard(tmp_path, "gripper")
                else:
                    peer = Guard(tmp_path, "gripper")
                    peer.publish_session("new", digest)
            else:
                peer.publish_session("original", "another")
            return controller.queue()

        if during_queue_check:
            controller.motion.GetCurrentCommandID.side_effect = change_peer
        else:
            change_peer()
        with pytest.raises(Unavailable, match="Peer session"):
            arm.move_tcp([.6, -.02, .086], [1, 0, 0, 0], context)
        controller.motion.MovL.assert_not_called()
        controller.robot_control.Stop.assert_not_called()
        assert not (tmp_path / "pending").exists()
    finally:
        peer.close()


@pytest.mark.parametrize("device,peer", [("arm", "gripper"), ("gripper", "arm")])
def test_restart_cannot_reuse_session_under_operation_lock(tmp_path, device, peer):
    with closing(Guard(tmp_path, peer)) as stale:
        stale.publish_session("old", "digest")
    context = Mock()
    headers = (("x-robonix-task-id", "job"), (f"x-robonix-{device}-session", "mine"),
               ("x-robonix-config-sha256", "digest"))
    with closing(Guard(tmp_path, device)) as caller, closing(Guard(tmp_path, "task")) as task:
        task.check_task("job", claim=True)
        with caller.operation():
            with pytest.raises(Busy):
                Guard(tmp_path, peer)
        with closing(Guard(tmp_path, peer)) as restarting, caller.operation():
            context.invocation_metadata.return_value = headers
            with pytest.raises(Unavailable, match="Missing peer"):
                caller.check_command(context, True, "mine", "digest")
            context.invocation_metadata.return_value = (*headers, (f"x-robonix-{peer}-session", "old"))
            with pytest.raises(Unavailable, match="Peer session"):
                caller.check_command(context, True, "mine", "digest")
            restarting.publish_session("new", "digest")
            with pytest.raises(Unavailable, match="Peer session"):
                caller.check_command(context, True, "mine", "digest")
            context.invocation_metadata.return_value = (*headers, (f"x-robonix-{peer}-session", "new"))
            caller.check_command(context, True, "mine", "digest")

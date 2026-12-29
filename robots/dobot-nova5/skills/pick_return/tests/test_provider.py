# SPDX-License-Identifier: MulanPSL-2.0
import asyncio
from contextlib import closing, contextmanager
import json
import os
from pathlib import Path
import stat
import tempfile
import subprocess
import time
import unittest
from unittest.mock import Mock, patch

import pytest

from handeye.workflow import save_json
from pick_return import driver as pick
from pick_return import session


@contextmanager
def devices(directory):
    with closing(session.Guard(directory)) as arm, closing(session.Guard(directory, "gripper")) as gripper:
        arm.publish_session("a", "config")
        gripper.publish_session("g", "config")
        yield {"arm": arm, "gripper": gripper}


def ready(folder):
    with closing(session.Guard(folder, "task")) as guard:
        guard.check_task("test", claim=True)
    return dict(phase="RUNNING", task_id="test", run=folder.name, hardware_session="a",
                gripper_session="g", config_sha256="config")


class PickLifecycleTest(unittest.TestCase):
    def test_contracts_declare_three_actions_with_status_and_cancel(self):
        expected = {f"robonix/skill/nova5_pick_return/{action}{suffix}"
                    for action in ("pick", "place", "home")
                    for suffix in ("", "/status", "/cancel")}
        with patch.object(pick.skill, "declare_capability") as declare:
            pick.skill._declare_mcp_handlers()
        self.assertEqual({call.kwargs["contract_id"] for call in declare.call_args_list}, expected)
        self.assertEqual(declare.call_count, 9)
        tools = asyncio.run(pick.skill._mcp_app.list_tools())
        self.assertEqual({tool.name for tool in tools}, {"pick", "place", "home", "status", "cancel"})
        schemas = {tool.name: tool.inputSchema for tool in tools}
        self.assertIn("target", schemas["pick"]["properties"])
        self.assertEqual(schemas["place"]["properties"], {})
        self.assertEqual(schemas["home"]["properties"], {})

    def test_provider_rejects_wrong_order_without_spawning(self):
        with tempfile.TemporaryDirectory() as directory:
            settings = Path(directory) / "settings.json"
            save_json(settings, {})
            with patch.multiple(pick, _config=settings, _active=True, _run=None), \
                    patch.object(pick.skill, "spawn") as spawn:
                with self.assertRaisesRegex(RuntimeError, "Cannot"):
                    pick.place(pick.Continue_Request())
                session.write(session.state_path(settings), {"phase": "FAILED"})
                with self.assertRaisesRegex(RuntimeError, "FAILED"):
                    pick.place(pick.Continue_Request())
                spawn.assert_not_called()

    def test_status_reports_action_completion_and_rejects_missing_result(self):
        with tempfile.TemporaryDirectory() as directory, devices(directory):
            folder = Path(directory)
            state = ready(folder)
            process = Mock()
            process.poll.return_value = 0
            for action in ("pick", "place", "home"):
                journal = folder / "task-state.json"
                session.write(journal, dict(state, action=action))
                session.write(folder / "result.json", {"action": action, "task_id": "test",
                                                       "detail": session.SUMMARY[action]})
                run = {"id": "test", "process": process, "state": "RUNNING", "journal": journal,
                       "action": action, "canceled": False, "folder": folder, "operation_dir": folder}
                with patch.multiple(pick, _run=run):
                    reply = pick.status(pick.GetStatus_Request(run_id="test"))
                    self.assertEqual(reply.state, "SUCCEEDED")
                    self.assertEqual(reply.detail, session.SUMMARY[action])
            (folder / "result.json").unlink()
            run["state"] = "RUNNING"
            with patch.multiple(pick, _run=run):
                reply = pick.status(pick.GetStatus_Request(run_id="test"))
                self.assertEqual(reply.state, "FAILED")
                self.assertIn("run.log", reply.detail)

    @patch.object(pick, "check_action", return_value=None)
    def test_mcp_dispatches_each_action_to_a_separate_worker(self, _check):
        with tempfile.TemporaryDirectory() as directory, devices(directory):
            root = Path(directory)
            settings = root / "settings.json"
            save_json(settings, {"operation_dir": str(root)})
            script = root / "worker.py"
            script.write_text(
                "import argparse\nfrom pathlib import Path\nfrom pick_return import session\n"
                "p = argparse.ArgumentParser()\n"
                "p.add_argument('--settings', type=Path)\n"
                "p.add_argument('--action')\np.add_argument('--result', type=Path)\n"
                "a = p.parse_args()\n"
                "with session.action_state(a.settings, a.action, run=a.result.parent.name) as (state, _, _):\n"
                "    state.update(hardware_session='a', gripper_session='g', config_sha256='config')\n"
                "    session.write(a.result, dict(action=a.action, task_id=state['task_id'], "
                "detail=session.SUMMARY[a.action]), exclusive=True)\n")
            with patch.multiple(pick, _script=script, _config=settings, _active=True,
                                _stopping=False, _run=None):
                for action in ("pick", "place", "home"):
                    args = {"target": "box"} if action == "pick" else {}
                    asyncio.run(pick.skill._mcp_app.call_tool(action, args))
                    process = pick._run["process"]
                    try:
                        process.wait(timeout=5)
                        reply = pick.status(pick.GetStatus_Request(run_id=pick._run["id"]))
                        self.assertEqual(reply.state, "SUCCEEDED",
                                         (pick._run["folder"] / "run.log").read_text())
                        self.assertEqual(reply.detail, session.SUMMARY[action])
                        self.assertEqual(session.read(session.state_path(settings))["phase"],
                                         session.AFTER[action])
                    finally:
                        if process.poll() is None:
                            process.kill()
                            process.wait(timeout=5)
                self.assertEqual(len(list((root / ".artifacts/skill-runs").iterdir())), 3)

    @patch.object(pick, "check_action", return_value=None)
    def test_deactivate_waits_for_workflow_cleanup(self, _check):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            settings = root / "settings.json"
            save_json(settings, {"artifacts_dir": "outputs"})
            script = root / "run.py"
            script.write_text("from pathlib import Path\nimport time, signal, sys\n"
                              "from pick_return import session\n"
                              "folder = Path(sys.argv[sys.argv.index('--result')+1]).parent\n"
                              "def cancel(*_):\n"
                              "    session.write(folder.parents[1]/'task-state.json', "
                              "dict(phase='FAILED', action='pick', run=folder.name, canceled=True))\n"
                              "    time.sleep(.15)\n"
                              "    Path(__file__).with_suffix('.stopped').touch()\n"
                              "    sys.exit(130)\n"
                              "signal.signal(signal.SIGINT, cancel)\n"
                              "Path(__file__).with_suffix('.ready').touch()\n"
                              "time.sleep(60)\n")
            with patch.multiple(pick, _script=script, _config=settings,
                                _active=True, _run=None):
                pick.pick(pick.Run_Request(target="box"))
                process = pick._run["process"]
                try:
                    self.assertEqual(pick._run["folder"].parent, root / "outputs/skill-runs")
                    deadline = time.monotonic() + 5
                    while not script.with_suffix('.ready').exists():
                        self.assertLess(time.monotonic(), deadline)
                        time.sleep(.01)
                    result = pick.deactivate()
                    self.assertIsInstance(result, pick.Ok)
                    self.assertIsNotNone(process.poll())
                    self.assertTrue(script.with_suffix('.stopped').exists())
                    pick.refresh()
                    self.assertEqual(pick._run["state"], "CANCELED")
                    self.assertFalse(pick._active)
                finally:
                    if process.poll() is None:
                        process.kill()
                        process.wait(timeout=5)

    def test_cleanup_timeout_prevents_reactivation_while_running(self):
        process = Mock()
        process.poll.return_value = None
        process.wait.side_effect = subprocess.TimeoutExpired("workflow", 15)
        folder = tempfile.TemporaryDirectory()
        self.addCleanup(folder.cleanup)
        run = {"process": process, "state": "RUNNING", "canceled": False,
               "action": "pick", "folder": Path(folder.name)}
        with patch.multiple(pick, _run=run, _active=True, _stopping=False,
                            _config=Path("configured")), patch.object(pick.os, "killpg"):
            result = pick.deactivate()
            self.assertIsInstance(result, pick.Err)
            self.assertIsInstance(pick.activate(), pick.Err)
            process.kill.assert_not_called()

    def test_unconfirmed_cancellation_is_failed(self):
        process = Mock()
        process.poll.return_value = 1
        process.wait.return_value = 1
        run = {"process": process, "state": "RUNNING", "canceled": True}
        with patch.multiple(pick, _run=run):
            pick.refresh()
            self.assertEqual(run["state"], "FAILED")
            self.assertIsInstance(pick.deactivate(), pick.Err)
            self.assertIsInstance(pick.deactivate(), pick.Err)

    @patch.object(pick, "check_action", return_value=None)
    def test_pick_reserves_space_for_place_and_home(self, _check):
        for count in (97, 98, 99):
            with self.subTest(count=count), tempfile.TemporaryDirectory() as temporary:
                root = Path(temporary)
                settings = root / "settings.json"
                save_json(settings, {})
                logs = root / ".artifacts/skill-runs"
                logs.parent.mkdir(mode=0o700)
                logs.mkdir(mode=0o700)
                for index in range(count):
                    (logs / str(index)).mkdir()
                with patch.multiple(pick, _config=settings, _active=True, _run=None), \
                        patch.object(pick.skill, "spawn") as spawn:
                    if count == 97:
                        pick.pick(pick.Run_Request(target="box"))
                        spawn.assert_called_once()
                    else:
                        with self.assertRaisesRegex(RuntimeError, "100 run records"):
                            pick.pick(pick.Run_Request(target="box"))
                        spawn.assert_not_called()

    @patch.object(pick, "check_action", return_value=None)
    def test_artifact_limit_refuses_a_new_workflow(self, _check):
        with tempfile.TemporaryDirectory() as temporary:
            root = Path(temporary)
            settings = root / "settings.json"
            save_json(settings, {"artifacts_dir": "outputs"})
            logs = root / "outputs/skill-runs"
            logs.parent.mkdir(mode=0o700)
            logs.mkdir(mode=0o700)
            for index in range(100):
                (logs / str(index)).mkdir(parents=True)
            with patch.multiple(pick, _script=root / "run.py", _config=settings,
                                _active=True, _run=None):
                with self.assertRaisesRegex(RuntimeError, "100 run records"):
                    pick.pick(pick.Run_Request(target="box"))
                self.assertIsNone(pick._run)
                self.assertEqual(len(list(logs.iterdir())), 100)


if __name__ == "__main__":
    unittest.main()


@pytest.mark.parametrize("handler, request_type", [
    (pick.status, pick.GetStatus_Request),
    (pick.cancel, pick.Cancel_Request),
])
@pytest.mark.parametrize("active", [False, True], ids=["no-run", "different-run"])
def test_unknown_run_id_is_rejected_without_disrupting_current_action(handler, request_type, active):
    process = Mock()
    run = {"id": "current", "state": "RUNNING", "process": process, "canceled": False} if active else None
    with patch.object(pick, "_run", run), patch.object(pick.os, "killpg") as signal:
        with pytest.raises(RuntimeError, match="Unknown Nova5 run ID"):
            handler(request_type(run_id="unknown"))
        signal.assert_not_called()
        process.poll.assert_not_called()
        assert pick._run is run
        if active:
            assert run["state"] == "RUNNING" and not run["canceled"]


def test_cancel_after_result_publication_does_not_reverse_success(tmp_path):
    process = Mock()
    process.poll.return_value = None
    journal = tmp_path / "task-state.json"
    session.write(journal, dict(ready(tmp_path), action="pick"))
    session.write(tmp_path / "result.json", {"action": "pick", "task_id": "test",
                                            "detail": session.SUMMARY["pick"]})
    run = {"id": "test", "process": process, "state": "RUNNING", "action": "pick",
           "canceled": False, "folder": tmp_path, "journal": journal, "operation_dir": tmp_path}
    with devices(tmp_path), patch.multiple(pick, _run=run), patch.object(pick.os, "killpg") as signal:
        assert not pick.cancel(pick.Cancel_Request(run_id="test")).accepted
        signal.assert_not_called()
        process.poll.return_value = 0
        pick.refresh()
        assert run["state"] == "SUCCEEDED"


@pytest.mark.parametrize("failure", ["cancel", "both", "restart"])
def test_late_completion_cannot_resume_after_cancel_write_failure(tmp_path, failure):
    process = Mock()
    process.poll.return_value = None
    journal = tmp_path / "task-state.json"
    session.write(journal, dict(ready(tmp_path), action="pick"))
    run = {"id": "job", "process": process, "state": "RUNNING", "action": "pick",
           "canceled": False, "folder": tmp_path, "journal": journal, "operation_dir": tmp_path}
    with devices(tmp_path), patch.multiple(pick, _run=run):
        with patch.object(session, "write", side_effect=OSError("disk full")), patch.object(pick.os, "killpg") as signal:
            reply = pick.cancel(pick.Cancel_Request(run_id="job"))
            assert reply.accepted and "Cannot save" in reply.detail
            signal.assert_called_once()
        session.write(tmp_path / "result.json", dict(action="pick", task_id="test",
                                                      detail=session.SUMMARY["pick"]), exclusive=True)
        process.poll.return_value = 0
        if failure != "restart":
            with patch.object(session, "write", wraps=session.write,
                              side_effect=OSError("disk full") if failure == "both" else None):
                pick.refresh()
            assert run["state"] == "FAILED"
    assert (tmp_path / "owner").read_text() == "test"
    with pytest.raises(RuntimeError, match="Cannot place"):
        session.require("place", session.read(journal))


@pytest.mark.parametrize("peer", ["arm", "gripper"])
def test_restart_after_worker_exit_prevents_completion(tmp_path, peer):
    journal = tmp_path / "task-state.json"
    session.write(journal, dict(ready(tmp_path), action="home"))
    with devices(tmp_path) as providers:
        providers[peer].close()
        with closing(session.Guard(tmp_path, peer)) as restarted:
            restarted.publish_session("different", "config")
            with pytest.raises(RuntimeError, match="Peer session"):
                session.finish(journal, tmp_path, "home", tmp_path.name, "test", canceled=False)
    assert session.read(journal)["phase"] == "RUNNING"
    assert (tmp_path / "owner").read_text() == "test"


@pytest.mark.parametrize("action", ["pick", "place", "home"])
@pytest.mark.parametrize("blocked", ["cancel", "arm", "gripper", "pending"])
def test_completion_cannot_override_cancel_or_active_fault(tmp_path, action, blocked):
    journal = tmp_path / "task-state.json"
    session.write(journal, dict(ready(tmp_path), action=action))
    session.write(tmp_path / "result.json", dict(action=action, task_id="test", detail=session.SUMMARY[action]))
    run = dict(process=Mock(), id="test", state="RUNNING", action=action, canceled=blocked == "cancel",
               folder=tmp_path, journal=journal, operation_dir=tmp_path)
    run["process"].poll.return_value = 0
    with devices(tmp_path) as providers, patch.multiple(pick, _run=run):
        if blocked == "pending":
            providers["arm"].mark_pending()
        elif blocked != "cancel":
            providers[blocked].mark_pending(stop_failed=True)
        reply = pick.status(pick.GetStatus_Request(run_id="test"))
        assert reply.state == "FAILED"
    assert session.read(journal)["phase"] in ("FAILED", "RUNNING")
    assert (tmp_path / "owner").read_text() == "test"


@pytest.mark.parametrize("fault", ["sync", "stop", "offline"])
def test_fault_while_publishing_phase_blocks_continuation(tmp_path, fault):
    action = "pick" if fault == "sync" else "home"
    journal = tmp_path / "task-state.json"
    session.write(journal, dict(ready(tmp_path), action=action))
    session.write(tmp_path / "result.json", dict(action=action, task_id="test", detail=session.SUMMARY[action]))
    process = Mock()
    process.poll.return_value = 0
    run = {"process": process, "id": "test", "state": "RUNNING", "action": action,
           "canceled": False, "folder": tmp_path, "journal": journal, "operation_dir": tmp_path}
    sync = os.fsync

    def interrupt(fd):
        if stat.S_ISDIR(os.fstat(fd).st_mode) and json.loads(journal.read_text())["phase"] == session.AFTER[action]:
            if fault == "sync":
                raise OSError("sync failed after replace")
            if fault == "stop":
                providers["arm"].mark_pending(stop_failed=True)
            else:
                providers["gripper"].close()
        sync(fd)

    with devices(tmp_path) as providers, patch.multiple(pick, _run=run):
        with patch.object(os, "fsync", side_effect=interrupt):
            reply = pick.status(pick.GetStatus_Request(run_id="test"))
        assert reply.state == "FAILED" and "Cannot confirm" in reply.detail
    assert (tmp_path / "owner").read_text() == "test"
    with pytest.raises(RuntimeError, match="confirmation interrupted"):
        session.read(journal)


def test_success_without_matching_journal_is_failed(tmp_path):
    process = Mock()
    process.poll.return_value = 0
    journal = tmp_path / "task-state.json"
    session.write(journal, {"phase": "FAILED", "task_id": "item", "action": "pick", "run": tmp_path.name})
    session.write(tmp_path / "result.json", {"action": "pick", "task_id": "item",
                                            "detail": session.SUMMARY["pick"]})
    run = {"process": process, "state": "RUNNING", "action": "pick",
           "canceled": False, "folder": tmp_path, "journal": journal, "operation_dir": tmp_path}
    with patch.multiple(pick, _run=run):
        pick.refresh()
        assert run["state"] == "FAILED"


def test_accepted_cancel_cannot_be_overwritten_by_late_result(tmp_path):
    process = Mock()
    process.poll.return_value = None
    journal = tmp_path / "task-state.json"
    run = {"id": "test", "process": process, "state": "RUNNING", "action": "pick",
           "canceled": False, "folder": tmp_path, "journal": journal}
    with patch.multiple(pick, _run=run), patch.object(pick.os, "killpg") as signal:
        assert pick.cancel(pick.Cancel_Request(run_id="test")).accepted
        assert pick.cancel(pick.Cancel_Request(run_id="test")).accepted
        signal.assert_called_once()
        with pytest.raises(FileExistsError):
            session.write(tmp_path / "result.json", {"action": "pick"}, exclusive=True)
        process.poll.return_value = 130
        session.write(journal, {"phase": "FAILED", "canceled": True, "run": "other", "action": "pick"})
        pick.refresh()
        assert run["state"] == "FAILED"

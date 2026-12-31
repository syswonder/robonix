# SPDX-License-Identifier: MulanPSL-2.0
"""Persist one pick/place/home task across separate worker invocations."""
from contextlib import closing, contextmanager
import fcntl
import hashlib
import json
import os
from pathlib import Path
import stat
import tempfile
import uuid

from robonix_device_guard import Guard, trusted_json


AFTER = {"pick": "HOLDING", "place": "PLACED", "home": "EMPTY"}
SUMMARY = {
    "pick": "Box grasped and held; place may now return it to its recorded position.",
    "place": "Box returned and gripper open; home may now return the arm.",
    "home": "Arm reached the configured home pose with the gripper open.",
}


def state_path(settings_file, settings=None):
    settings_file = Path(settings_file)
    if settings is None:
        settings = trusted_json(settings_file)[0]
    return settings_file.parent / settings.get("artifacts_dir", ".artifacts") / "task-state.json"


def private_directory(path):
    path.mkdir(mode=0o700, parents=True, exist_ok=True)
    info = path.lstat()
    if (not stat.S_ISDIR(info.st_mode) or info.st_uid != os.geteuid()
            or stat.S_IMODE(info.st_mode) != 0o700):
        raise ValueError("Task artifacts need a private, user-owned directory with mode 0700")


def read(path, *, new_task=False):
    private_directory(path.parent)
    try:
        path.with_suffix(".pending").lstat()
    except FileNotFoundError:
        pass
    else:
        if not new_task:
            raise RuntimeError("Task confirmation interrupted. Inspect the installation and journal")
    if path.is_symlink():
        raise ValueError("Task journal cannot be a symbolic link")
    if not path.exists():
        return {"phase": "EMPTY"}
    state = json.loads(path.read_text(encoding="utf-8"))
    if not isinstance(state, dict) or state.get("phase") not in {
            "EMPTY", "HOLDING", "PLACED", "RUNNING", "FAILED"}:
        raise RuntimeError("Invalid task state; inspect hardware and the task journal")
    return state


def fingerprint(settings, signature):
    data = json.dumps([settings, signature], sort_keys=True, allow_nan=False)
    return hashlib.sha256(data.encode()).hexdigest()


def has_grasp(state):
    # Only place can inherit a confirmed pick across a failed or interrupted attempt.
    return state["phase"] == "HOLDING" or (
        state["phase"] in ("FAILED", "RUNNING") and state.get("action") == "place"
        and state.get("hand", {}).get("grip_status_raw") == 2
    )


def require(action, state):
    if action in ("pick", "home"):
        return
    if action != "place" or not has_grasp(state):
        raise RuntimeError(f"Cannot {action} without a confirmed grasp (phase {state['phase']})")


def write(path, state, *, exclusive=False):
    private_directory(path.parent)
    fd, temporary = tempfile.mkstemp(dir=path.parent)
    try:
        with os.fdopen(fd, "w", encoding="utf-8") as stream:
            json.dump(state, stream, indent=2, allow_nan=False)
            stream.write("\n")
            stream.flush()
            os.fsync(stream.fileno())
        if exclusive:
            # Cancellation and completion compete for the same per-run result.
            os.link(temporary, path)
        else:
            os.replace(temporary, path)
    finally:
        Path(temporary).unlink(missing_ok=True)
    directory = os.open(path.parent, os.O_DIRECTORY)
    try:
        os.fsync(directory)
    finally:
        os.close(directory)


@contextmanager
def locked_state(path, *, new_task=False):
    private_directory(path.parent)
    fd = os.open(path.with_suffix(".lock"), os.O_RDWR | os.O_NOFOLLOW | os.O_CREAT, 0o600)
    with os.fdopen(fd, "r+b") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError:
            raise RuntimeError("Another Nova5 action owns this task journal") from None
        yield read(path, new_task=new_task)


@contextmanager
def action_state(settings_file, action, *, run=None, check_empty=None):
    settings = trusted_json(settings_file)[0]
    path = state_path(settings_file, settings)
    new_task = action in ("pick", "home")
    with locked_state(path, new_task=new_task) as state:
        require(action, state)
        directory = settings["operation_dir"]
        if not Path(directory).is_absolute():
            raise ValueError("operation_dir must be absolute")
        with closing(Guard(directory, "task")) as guard:
            if new_task:
                previous = state.get("task_id")
                if has_grasp(state):
                    if check_empty is None:
                        raise RuntimeError("Cannot replace a task without checking the gripper")
                    check_empty(settings, previous, guard)
                state = {"task_id": uuid.uuid4().hex}
                guard.check_task(state["task_id"], claim=True, previous=previous)
            else:
                guard.check_task(state["task_id"])
                state.pop("canceled", None)
            task_id = state["task_id"]
            if run:
                state["run"] = run
            write(path, {**state, "phase": "RUNNING", "action": action})
            try:
                if new_task:
                    path.with_suffix(".pending").unlink(missing_ok=True)
                yield state, settings, guard
                guard.check_task(task_id)
                # Only the parent knows whether a cancellation failed to reach disk.
                write(path, {**state, "phase": "RUNNING", "action": action})
            except BaseException as error:
                canceled = isinstance(error, SystemExit) and error.code == 130
                write(path, {**state, "phase": "FAILED", "action": action, "canceled": canceled})
                raise


def finish(path, directory, action, run, task_id, *, canceled):
    with locked_state(path) as state:
        if (state["phase"] != "RUNNING" or state.get("run") != run
                or state.get("action") != action or state.get("task_id") != task_id):
            raise RuntimeError("Action result mismatch")
        if canceled:
            write(path, {**state, "phase": "FAILED"})
            return
        phase = AFTER[action]
        with closing(Guard(directory, "task")) as guard:
            with guard.finish_action(task_id, state["hardware_session"], state["gripper_session"],
                                     state["config_sha256"], release=phase == "EMPTY"):
                # A directory sync can fail after the new phase is already visible.
                pending = path.with_suffix(".pending")
                write(pending, {"run": run}, exclusive=True)
                write(path, {**state, "phase": phase})
            pending.unlink()

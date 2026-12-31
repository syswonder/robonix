# SPDX-License-Identifier: MulanPSL-2.0
"""Expose separate pick, place and home capabilities with shared task state."""
import os
import json
from pathlib import Path
import signal
import subprocess
import sys
import tempfile
import threading
import uuid

from robonix_api import Err, Ok, Skill
from nova5_pick_return_mcp import (Cancel_Request, Cancel_Response,
                                   GetStatus_Request, GetStatus_Response,
                                   Run_Request, Run_Response,
                                   Continue_Request, Continue_Response)
from robonix_device_guard import trusted_json
from nova5_wrist.calibration import load_calibration
from pick_return import session
from pick_return.run import check_setup


skill = Skill(id="nova5_pick_return", namespace="robonix/skill/nova5_pick_return")
_lock = threading.Lock()
_config = None
_active = False
_stopping = False
_run = None
_script = Path(__file__).with_name("run.py")


def refresh():
    if _run is None or _run["state"] != "RUNNING":
        return
    code = _run["process"].poll()
    if code is None:
        return
    _run["state"] = "FAILED"
    if code in (0, 130):
        try:
            action = _run["action"]
            result = json.loads((_run["folder"] / "result.json").read_text())
            if result["action"] != action:
                raise ValueError("Action result mismatch")
            if code == 130 and _run["canceled"] and result.get("canceled") is True:
                journal = session.read(_run["journal"])
                if (not _run.get("error") and journal.get("run") == _run["folder"].name
                        and journal.get("action") == action and journal["phase"] == "FAILED"
                        and journal.get("canceled") is True):
                    _run["state"] = "CANCELED"
            elif code == 0 and "canceled" not in result:
                if result["detail"] != session.SUMMARY[action]:
                    raise ValueError("Action result mismatch")
                session.finish(_run["journal"], _run["operation_dir"], action, _run["folder"].name,
                               result["task_id"], canceled=_run["canceled"])
                if not _run["canceled"]:
                    _run["detail"] = result["detail"]
                    _run["state"] = "SUCCEEDED"
        except (OSError, ValueError, KeyError, TypeError, RuntimeError) as error:
            reason = str(error) if isinstance(error, RuntimeError) else type(error).__name__
            _run.setdefault("error", f"Cannot confirm the task result ({reason}). ")


@skill.on_init
def initialize(config):
    global _config
    if not isinstance(config.get("settings"), str):
        return Err("Provide an absolute workflow settings path")
    settings = Path(config["settings"])
    if not settings.is_absolute() or settings.is_symlink() or not settings.is_file() or not _script.is_file():
        return Err("Provide an absolute workflow settings path")
    with _lock:
        refresh()
        if _stopping or (_run and _run["state"] == "RUNNING"):
            return Err("The previous workflow has not finished cleanup")
        _config = settings.resolve()
    return Ok()


@skill.on_activate
def activate():
    global _active
    with _lock:
        refresh()
        if _config is None or _stopping or (_run and _run["state"] == "RUNNING"):
            return Err("Nova5 workflow is unconfigured or still running")
        _active = False
        try:
            settings, _ = trusted_json(_config)
            config, _, _, signature = load_calibration(
                _config.parent / settings["calibration_config"], vision=False)
        except OSError:
            return Err("Cannot read Nova5 settings or calibration")
        except (ValueError, KeyError, TypeError) as error:
            return Err(f"Cannot verify Nova5 setup: {error}")
        _active = (settings, signature[0], config["_plane"])
    return Ok()


@skill.on_shutdown
@skill.on_deactivate
def deactivate():
    global _active, _stopping
    with _lock:
        _active = False
        _stopping = True
        refresh()
        cancel_active()
        process = _run["process"] if _run else None
    try:
        if process is not None:
            process.wait(timeout=15)
            with _lock:
                refresh()
                if _run["canceled"] and _run["state"] != "CANCELED":
                    return Err("Workflow exited without confirmed cleanup. Inspect run.log")
        return Ok()
    except subprocess.TimeoutExpired:
        return Err("Workflow cleanup is still running; hardware stop is unconfirmed")
    finally:
        with _lock:
            refresh()
            _stopping = False


def cancel_active():
    if _run is None or _run["state"] != "RUNNING":
        return False
    if _run["canceled"]:
        return True
    try:
        session.write(_run["folder"] / "result.json",
                      {"action": _run["action"], "canceled": True}, exclusive=True)
    except FileExistsError:
        return False
    except (OSError, ValueError):
        _run["error"] = "Cannot save cancellation. Check stop and task state. "
    _run["canceled"] = True
    try:
        os.killpg(_run["process"].pid, signal.SIGINT)
    except ProcessLookupError:
        refresh()
    return True


def log_path():
    return Path("skill-runs") / _run["folder"].name / "run.log"


def check_action(settings_file, settings, action):
    try:
        config, _, _, signature = load_calibration(
            settings_file.parent / settings["calibration_config"], vision=action != "home")
        check_setup(config, settings, action)
        if (settings, signature[0], config["_plane"]) != _active:
            raise ValueError("Settings or calibration changed. Reactivate the skill")
    except OSError as error:
        raise RuntimeError("Cannot read Nova5 calibration") from error
    except (ValueError, KeyError, TypeError) as error:
        raise RuntimeError(f"Cannot verify Nova5 setup: {error}") from error


def start_action(action):
    global _run
    with _lock:
        refresh()
        if not _active:
            raise RuntimeError("Nova5 skill is not active; activate it before requesting an action")
        if _run is not None and _run["state"] == "RUNNING":
            raise RuntimeError("A Nova5 action is already running")
        settings = _config
        values, _ = trusted_json(settings)
        journal = session.state_path(settings, values)
        session.private_directory(journal.parent)
        if action == "place":
            session.require(action, session.read(journal))
        check_action(settings, values, action)
        logs = journal.parent / "skill-runs"
        session.private_directory(logs)
        remaining = {"pick": 3, "place": 2, "home": 1}[action]
        if sum(p.is_dir() for p in logs.iterdir()) + remaining > 100:
            raise RuntimeError("Limit of 100 run records. Archive completed tasks before starting another")
        folder = Path(tempfile.mkdtemp(prefix="nova5-skill-", dir=logs))
        process = skill.spawn([sys.executable, str(_script), "--settings", str(settings),
                              "--action", action, "--result", str(folder / "result.json")],
                              log=folder / "run.log")
        _run = {"id": uuid.uuid4().hex, "process": process,
                "state": "RUNNING", "canceled": False, "folder": folder, "action": action,
                "journal": journal, "operation_dir": values.get("operation_dir"),
                "detail": f"{action} running"}
        return {"run_id": _run["id"], "detail": f"Nova5 {action} started"}


@skill.mcp("robonix/skill/nova5_pick_return/pick")
def pick(request: Run_Request) -> Run_Response:
    """Grasp the configured box and leave it held."""
    if request.target != "box":
        raise ValueError('Unsupported target; call pick with target="box"')
    return Run_Response(**start_action("pick"))


@skill.mcp("robonix/skill/nova5_pick_return/place")
def place(request: Continue_Request) -> Continue_Response:
    """Return the held box to the position recorded by pick."""
    return Continue_Response(**start_action("place"))


@skill.mcp("robonix/skill/nova5_pick_return/home")
def home(request: Continue_Request) -> Continue_Response:
    """Return to the configured home pose after successful placement."""
    return Continue_Response(**start_action("home"))


@skill.mcp("robonix/skill/nova5_pick_return/pick/status", aliases=(
    "robonix/skill/nova5_pick_return/place/status",
    "robonix/skill/nova5_pick_return/home/status",
))
def status(request: GetStatus_Request) -> GetStatus_Response:
    """Report the requested action's current state by run ID."""
    with _lock:
        if _run is None or request.run_id != _run["id"]:
            raise RuntimeError("Unknown Nova5 run ID")
        refresh()
        detail = (_run["detail"] if _run["state"] == "SUCCEEDED" else
                  f"{_run.get('error', '')}{_run['action']} {_run['state']}. Inspect {log_path()}. "
                  "Check the devices before requesting a new task. Do not retry automatically.")
        return GetStatus_Response(state=_run["state"], detail=detail)


@skill.mcp("robonix/skill/nova5_pick_return/pick/cancel", aliases=(
    "robonix/skill/nova5_pick_return/place/cancel",
    "robonix/skill/nova5_pick_return/home/cancel",
))
def cancel(request: Cancel_Request) -> Cancel_Response:
    """Request cancellation by run ID and wait for status to confirm it."""
    with _lock:
        if _run is None or request.run_id != _run["id"]:
            raise RuntimeError("Unknown Nova5 run ID")
        refresh()
        if not cancel_active():
            return Cancel_Response(accepted=False, detail="Action already finished or completing")
        if _run.get("error"):
            return Cancel_Response(accepted=True, detail=_run["error"].strip())
        return Cancel_Response(accepted=True, detail="Cancellation requested; check physical state")


if __name__ == "__main__":
    skill.run()

# SPDX-License-Identifier: MIT
"""Translate Robonix velocity and posture commands to Y20W NAV_CONTROL frames."""

import json
import logging
import math
import threading
import time

import chassis_pb2
import quadruped_pb2
import std_msgs_pb2
from robonix_api import Err, Ok, Primitive

from chassis_lcm.lcm_driver import LcmChassisDriver


chassis_lcm = Primitive(id="chassis_lcm", namespace="robonix/primitive/chassis")
log = logging.getLogger("chassis_lcm")
POSTURES = {"crouch": 1, "stand": 2, "dance": 3}

_lock = threading.RLock()
_cancel = threading.Event()
_worker = None
_driver = None
_active = False
_cfg = {}


def _finite(value, key):
    value = float(value)
    if not math.isfinite(value):
        raise ValueError(f"{key} must be finite")
    return value


def _response(status, **fields):
    payload = json.dumps({"status": status, **fields})
    return chassis_pb2.ExecuteMoveCommand_Response(status=std_msgs_pb2.String(data=payload))


def _send_stop():
    _driver.send_stop_frames(_cfg["stop_frame_count"], 1.0 / _cfg["send_rate_hz"])


def _motion(vx, vy, wz, duration):
    deadline = time.monotonic() + duration
    try:
        while not _cancel.is_set() and time.monotonic() < deadline:
            _driver.send_velocity(vx, vy, wz)
            _cancel.wait(min(1.0 / _cfg["send_rate_hz"], max(0, deadline - time.monotonic())))
    except Exception:
        log.exception("Failed to publish motion")
    finally:
        try:
            _send_stop()
        except Exception:
            log.exception("Failed to publish the final stop")


def _busy():
    return _worker is not None and _worker.is_alive()


def _stop():
    # The worker never takes _lock. No subsequent command can overtake this stop.
    if _busy():
        _cancel.set()
        _worker.join(timeout=1.0)
        if _busy():
            raise RuntimeError("motion worker did not stop")
    _send_stop()


def _velocity(command):
    if command.forward_m or command.rotate_deg:
        raise ValueError("Y20W only accepts planar velocity commands")
    if command.linear_z or command.angular_x or command.angular_y:
        raise ValueError("Y20W supports planar motion only")
    axes = []
    for field, key in (("linear_x", "max_linear_speed"), ("linear_y", "max_lateral_speed"),
                       ("angular_z", "max_angular_speed")):
        value = _finite(getattr(command, field), field)
        limit = _cfg[key]
        axes.append(max(-limit, min(limit, value)))
    return axes


@chassis_lcm.grpc("robonix/primitive/chassis/move")
def move(req, ctx):
    global _worker
    with _lock:
        if not _active:
            return _response("rejected", reason="primitive is not active")
        try:
            vx, vy, wz = _velocity(req.command)
            if not (vx or vy or wz):
                _stop()
                return _response("accepted", action="stop")
            duration = _finite(req.command.duration_sec, "duration_sec") or _cfg["default_duration_sec"]
            if not 0 < duration <= _cfg["max_duration_sec"]:
                raise ValueError("duration_sec outside configured bounds")
            if _busy():
                raise RuntimeError("another move command is running")
            _cancel.clear()
            _worker = threading.Thread(target=_motion, args=(vx, vy, wz, duration), daemon=True)
            _worker.start()
            return _response("accepted", linear_x=vx, linear_y=vy, angular_z=wz,
                             duration_sec=duration, dry_run=_cfg["dry_run"])
        except Exception as exc:
            log.warning("Rejected move: %s", exc)
            return _response("rejected", reason=str(exc))


@chassis_lcm.grpc("robonix/primitive/quadruped/posture")
def posture(req, ctx):
    response = quadruped_pb2.SetPosture_Response
    with _lock:
        if not _active or _busy():
            return response(success=False, message="chassis is inactive or moving")
        state = POSTURES.get(req.posture_name)
        if state is None:
            return response(success=False, message="unsupported Y20W posture")
        try:
            _driver.send_velocity(0.0, 0.0, 0.0, state=state)
        except Exception as exc:
            return response(success=False, message=str(exc))
        message = "dry run" if _cfg["dry_run"] else "posture frame sent"
        return response(success=True, message=message)


@chassis_lcm.on_init
def init(cfg: dict):
    global _driver, _cfg
    with _lock:
        if _active or _busy():
            return Err("deactivate the chassis before changing configuration")
        try:
            settings = {}
            for key, default in (("max_linear_speed", 0.9), ("max_lateral_speed", 0.3),
                                 ("max_angular_speed", 0.05), ("send_rate_hz", 20.0),
                                 ("default_duration_sec", 0.5), ("max_duration_sec", 2.0)):
                settings[key] = _finite(cfg.get(key, default), key)
                if settings[key] < 0:
                    raise ValueError(f"{key} must be nonnegative")
            if not 0 < settings["default_duration_sec"] <= settings["max_duration_sec"]:
                raise ValueError("invalid duration limits")
            settings["stop_frame_count"] = int(cfg.get("stop_frame_count", 1))
            if settings["send_rate_hz"] < 1 or settings["stop_frame_count"] < 1:
                raise ValueError("invalid send rate or stop frame count")
            settings["dry_run"] = cfg.get("dry_run", True)
            if not isinstance(settings["dry_run"], bool):
                raise ValueError("dry_run must be a YAML boolean")
            _driver = LcmChassisDriver(
                lcm_url=cfg.get("lcm_url", "udpm://239.255.76.67:7667?ttl=1"),
                channel=cfg.get("lcm_channel", "NAV_CONTROL"),
                walk_state=int(cfg.get("walk_state", 0)),
                stop_state=int(cfg.get("stop_state", 0)),
                dry_run=settings["dry_run"],
            )
            _cfg = settings
        except Exception as exc:
            _driver = None
            return Err(str(exc))
    return Ok()


@chassis_lcm.on_activate
def activate():
    global _active
    with _lock:
        if _driver is None:
            return Err("chassis is not initialized")
        _active = True
    return Ok()


@chassis_lcm.on_deactivate
@chassis_lcm.on_shutdown
def shutdown():
    global _active
    with _lock:
        if _active or _busy():
            _active = False
            try:
                _stop()
            except Exception as exc:
                return Err(f"could not stop chassis: {exc}")
    return Ok()


if __name__ == "__main__":
    chassis_lcm.run()

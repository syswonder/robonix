# SPDX-License-Identifier: Apache-2.0
"""Lite3 chassis primitive with hardware and MuJoCo simulation backends."""

from __future__ import annotations

import asyncio
import json
import logging
import math
import os
import threading
import time
from contextlib import ExitStack
from functools import partial

from robonix_api import Deferred, Err, Ok, Primitive
from robonix_api.ros import RosBackend

from .backends import Backend, create_backend
from .backends.feedback import Feedback
from .config import parse_config, positive_number

logging.basicConfig(
    level=os.environ.get("LITE3_LOG_LEVEL", "INFO"),
    format="[lite3] %(message)s",
)
log = logging.getLogger("lite3")

lite3_quadruped = Primitive(id="lite3_quadruped", namespace="robonix/primitive/chassis")

cmd_vel_pub = None
_odom_yaw: float | None = None
_odom_stamp = 0.0
_odom_cv = threading.Condition()
# Serialize publication and cancellation. A previous call must never resume
# after a fast deactivate/activate or stop a newer command in its finally block.
_motion: object | None = None
_POSTURE = object()
_active = False
_lifecycle = threading.Lock()
_resources = ExitStack()

_config = None
_last_stream = -math.inf
_sim_stamp = None
_backend: Backend | None = None

import quadruped_mcp
import chassis_pb2
import health_pb2
import std_msgs_pb2
from quadruped_pb2 import SetPosture_Request, SetPosture_Response


@lite3_quadruped.grpc(
    "robonix/primitive/chassis/move",
    description=(
        "Move or rotate the Lite3 base. Use forward_m for signed forward/backward "
        "distance, rotate_deg for signed in-place yaw rotation (positive is "
        "counter-clockwise/left, negative is clockwise/right), or angular_z with "
        "duration_sec for raw yaw velocity. The robot must already be standing."
    ),
)
def move(
    req: chassis_pb2.ExecuteMoveCommand_Request,
    context=None,
) -> chassis_pb2.ExecuteMoveCommand_Response:
    global _motion
    with _odom_cv:
        if not _active or cmd_vel_pub is None:
            return _response("error", error="Lite3 is inactive")
        if _motion is not None or _stream_busy():
            return _response("error", error="motion already in progress")
        token = _motion = object()
        config = _config
    try:
        if context is not None:

            def cancel():
                with _odom_cv:
                    if token is _motion:
                        _cancel_motion()

            if not context.add_callback(cancel) or not context.is_active():
                return _response("error", error="caller disconnected")
        return _execute(req.command, token, config)
    except (ValueError, RuntimeError, OSError, OverflowError) as error:
        return _response("error", error=str(error))
    finally:
        with _odom_cv:
            if _motion is token:
                _motion = None


def _response(status, **details):
    return chassis_pb2.ExecuteMoveCommand_Response(
        status=std_msgs_pb2.String(
            data=json.dumps({"status": status, **details}, allow_nan=False)
        )
    )


def _execute(msg, token, config):
    from geometry_msgs.msg import Twist

    for name in (
        "linear_x",
        "linear_y",
        "linear_z",
        "angular_x",
        "angular_y",
        "angular_z",
        "duration_sec",
        "forward_m",
        "rotate_deg",
    ):
        if not math.isfinite(getattr(msg, name)):
            raise ValueError(f"{name} must be finite")
    if msg.duration_sec < 0:
        raise ValueError("duration_sec cannot be negative")

    speed = config.speed
    angular_speed = config.angular_speed
    default_duration = config.duration
    tolerance = math.radians(config.tolerance)
    tw = Twist()
    if msg.forward_m:
        mode = "forward_m"
        tw.linear.x = math.copysign(speed, msg.forward_m)
        duration = positive_number("computed duration", abs(msg.forward_m) / speed)
    elif msg.rotate_deg:
        return _rotate_closed_loop(token, msg.rotate_deg, angular_speed, tolerance)
    else:
        mode = "velocity"
        tw.linear.x, tw.linear.y, tw.linear.z = msg.linear_x, msg.linear_y, msg.linear_z
        tw.angular.x, tw.angular.y, tw.angular.z = (
            msg.angular_x,
            msg.angular_y,
            msg.angular_z,
        )
        duration = msg.duration_sec or default_duration

    with _odom_cv:
        deadline = time.monotonic() + duration
        try:
            while True:
                _check_motion(token)
                remaining = deadline - time.monotonic()
                if remaining <= 0:
                    break
                cmd_vel_pub.publish(tw)
                _odom_cv.wait_for(
                    lambda: token is not _motion, timeout=min(0.1, remaining)
                )
        finally:
            if token is _motion:
                cmd_vel_pub.publish(Twist())
    return _response(
        "done",
        mode=mode,
        duration_sec=duration,
        linear_x=tw.linear.x,
        angular_z=tw.angular.z,
        actual_rotate_deg=0.0,
    )


def _check_motion(token):
    if token is not _motion:
        raise RuntimeError("motion interrupted")
    if _odom_yaw is None or time.monotonic() - _odom_stamp > 1.0:
        raise RuntimeError("fresh odometry unavailable")


def _wrap_angle(rad: float) -> float:
    return math.atan2(math.sin(rad), math.cos(rad))


def _on_odom(msg) -> None:
    global _odom_yaw, _odom_stamp, _sim_stamp
    q = msg.pose.pose.orientation
    norm = math.hypot(q.x, q.y, q.z, q.w)
    with _odom_cv:
        if _config and _config.raw.get("use_sim_time"):
            stamp = msg.header.stamp.sec * 10**9 + msg.header.stamp.nanosec
            if _sim_stamp is not None and stamp <= _sim_stamp:
                if stamp < _sim_stamp:
                    _sim_stamp = stamp
                    _odom_yaw = None
                    if _motion is not None and _motion is not _POSTURE:
                        _cancel_motion()
                return
            _sim_stamp = stamp
        if not math.isfinite(norm) or norm == 0:
            _odom_yaw = None
        else:
            x, y, z, w = (v / norm for v in (q.x, q.y, q.z, q.w))
            _odom_yaw = math.atan2(2 * (w * z + x * y), 1 - 2 * (y * y + z * z))
            _odom_stamp = time.monotonic()
        _odom_cv.notify_all()


def _rotate_closed_loop(token, target_deg, max_speed, tolerance):
    from geometry_msgs.msg import Twist

    target = math.radians(target_deg)
    timeout = max(5.0, abs(target) / max_speed * 2.5 + 2.0)
    positive_number("rotation timeout", timeout)
    started = time.monotonic()
    accumulated = 0.0
    command = Twist()
    with _odom_cv:
        try:
            if _odom_yaw is None or started - _odom_stamp > 1.0:
                _odom_cv.wait(timeout=1.0)
            _check_motion(token)
            previous = _odom_yaw
            while time.monotonic() - started < timeout:
                _odom_cv.wait(timeout=0.1)
                _check_motion(token)
                accumulated += _wrap_angle(_odom_yaw - previous)
                previous = _odom_yaw
                remaining = target - accumulated
                if abs(remaining) <= tolerance:
                    return _response(
                        "done",
                        mode="rotate_deg",
                        duration_sec=time.monotonic() - started,
                        linear_x=0.0,
                        angular_z=0.0,
                        actual_rotate_deg=math.degrees(accumulated),
                    )
                speed = min(max_speed, max(0.15, abs(remaining) * 1.2))
                command.angular.z = math.copysign(speed, remaining)
                cmd_vel_pub.publish(command)
            raise RuntimeError("rotation timeout")
        except RuntimeError as error:
            return _response(
                "error",
                mode="rotate_deg",
                error=str(error),
                requested_rotate_deg=target_deg,
                actual_rotate_deg=math.degrees(accumulated),
            )
        finally:
            if token is _motion:
                cmd_vel_pub.publish(Twist())


@lite3_quadruped.grpc("robonix/primitive/quadruped/posture")
def set_posture(req: SetPosture_Request) -> SetPosture_Response:
    return _request_posture(req)


@lite3_quadruped.mcp("robonix/primitive/quadruped/posture")
async def pilot_posture(req: quadruped_mcp.SetPosture_Request) -> quadruped_mcp.SetPosture_Response:
    """Stand up (posture_name=stand) or sit down (posture_name=sit) in place. Never retry a toggle."""
    if req.posture_name not in ("stand", "sit"):
        return quadruped_mcp.SetPosture_Response(success=False, message="Expected stand or sit")
    result = await asyncio.to_thread(_request_posture, req, confirm=True)
    return quadruped_mcp.SetPosture_Response(success=result.success, message=result.message)


def _request_posture(req, *, confirm=False) -> SetPosture_Response:
    global _motion
    if not _lifecycle.acquire(blocking=False):
        return SetPosture_Response(success=False, message="Lite3 busy")
    try:
        with _odom_cv:
            if not _active or _backend is None:
                return SetPosture_Response(success=False, message="Lite3 inactive")
            if _motion is not None or _stream_busy():
                if (
                    _backend.name != "simulation"
                    or req.posture_name != "emergency_stop"
                ):
                    return SetPosture_Response(
                        success=False, message="motion already in progress"
                    )
                _cancel_motion()
            _motion = _POSTURE
        try:
            success, message = _backend.set_posture(req.posture_name)
            if success and confirm and _backend.name == "hardware":
                success, message = _backend.confirm_posture(req.posture_name)
                log.info("Pilot posture %s: %s", req.posture_name, message)
        finally:
            with _odom_cv:
                _motion = None
    except (OSError, RuntimeError) as error:
        success, message = False, f"posture request failed: {error}"
    finally:
        _lifecycle.release()
    return SetPosture_Response(success=success, message=message)


# ── chassis telemetry → Robonix health ───────────────────────────────────
HEALTH_STREAM_INTERVAL_S = 0.5
STATUS_STALE_S = 5.0

_status_lock = threading.Lock()
_status: dict = {}
_status_seen = 0.0
_health_stop = threading.Event()


def _on_status(msg) -> None:
    """Cache validated motion host telemetry for the health stream."""
    global _status_seen
    with _status_lock:
        _status.update(
            battery_level=float(msg.battery_level),
            is_charging=bool(msg.is_charging),
            error_state=int(msg.error_state),
        )
        _status_seen = time.monotonic()


# Soma expects a composite frame. Deployments may opt into sensor liveness.
SENSOR_STALE_S = 5.0

_sensor_lock = threading.Lock()
_sensor_seen: dict[str, float] = {}


def _mark_sensor(name: str, _msg) -> None:
    with _sensor_lock:
        _sensor_seen[name] = time.monotonic()


def _sensor_fresh(name: str, now: float) -> bool:
    with _sensor_lock:
        seen = _sensor_seen.get(name)
    return seen is not None and now - seen < SENSOR_STALE_S


def _audio_bridge_listening(expected_port) -> bool:
    """True while the audio bridge owns its TCP port (LISTEN or ESTABLISHED)."""
    try:
        with open("/proc/net/tcp", encoding="ascii") as fh:
            next(fh)
            for line in fh:
                fields = line.split()
                if len(fields) < 4 or ":" not in fields[1]:
                    continue
                port = int(fields[1].rsplit(":", 1)[1], 16)
                if port == expected_port and fields[3] in ("0A", "01"):
                    return True
    except (OSError, ValueError):
        return False
    return False


def _robot_audio_card_present(expected_card) -> bool:
    """True while the on-board USB audio card is enumerated by ALSA."""
    try:
        with open("/proc/asound/cards", encoding="ascii") as fh:
            for line in fh:
                if "[" not in line or "]" not in line:
                    continue
                card_id = line.split("[", 1)[1].split("]", 1)[0].strip()
                if card_id == expected_card:
                    return True
    except OSError:
        return False
    return False


def _health_state() -> health_pb2.HealthState:
    """Project the cached chassis telemetry onto the Lite3 Soma components.

    Component ids match soma.yaml (body/base, body/base/battery). Soma maps a
    non-zero ``body/base/error`` control to an active fault, ``.../online`` to
    component availability, and ``body/base/battery`` to the power source.
    Sensor availability is reported as ``body/base/torso/<component>/online``.
    """
    with _status_lock:
        snapshot = dict(_status)
        age = time.monotonic() - _status_seen if _status_seen else None

    readings = []
    if age is not None:
        online = 1.0 if age < STATUS_STALE_S else 0.0
        readings.append(
            health_pb2.SensorReading(name="body/base/online", current_a=online)
        )
        readings.append(
            health_pb2.SensorReading(name="body/base/battery/online", current_a=online)
        )
        if age < STATUS_STALE_S:
            readings.append(
                health_pb2.SensorReading(
                    name="body/base/error", current_a=float(snapshot["error_state"])
                )
            )
            # Unmeasured battery scalars stay at the -1 sentinel: Soma treats
            # negative values as unavailable, while a protobuf default of 0.0
            # would read as a real (and alarming) 0 V / 0 °C.
            readings.append(
                health_pb2.SensorReading(
                    name="body/base/battery",
                    temp_c=-1.0,
                    voltage=-1.0,
                    current_a=-1.0,
                    battery_percent=snapshot["battery_level"],
                )
            )
    now = time.monotonic()
    cfg = _config
    raw = cfg.raw if cfg and cfg.backend == "hardware" else {}
    components = {key: _sensor_fresh(key, now) for key in raw.get("health_topics", {})}
    if raw.get("audio_bridge_port"):
        components["client_audio"] = _audio_bridge_listening(raw["audio_bridge_port"])
    if raw.get("audio_card"):
        components["robot_audio"] = _robot_audio_card_present(raw["audio_card"])
    for component, online in components.items():
        readings.append(
            health_pb2.SensorReading(
                name=f"body/base/torso/{component}/online",
                current_a=1.0 if online else 0.0,
            )
        )
    return health_pb2.HealthState(
        voltage=-1.0,
        charging=age is not None
        and age < STATUS_STALE_S
        and bool(snapshot["is_charging"]),
        remaining_s=-1,
        readings=readings,
    )


@lite3_quadruped.grpc(
    "robonix/primitive/health/state",
    description=(
        "Read the latest Lite3 chassis telemetry (battery, charging, fault "
        "code) as a Robonix health frame."
    ),
)
def get_health_state(
    _request: health_pb2.GetHealthState_Request,
) -> health_pb2.GetHealthState_Response:
    return health_pb2.GetHealthState_Response(state=_health_state())


@lite3_quadruped.grpc(
    "robonix/primitive/health/stream",
    description="Stream Lite3 chassis telemetry into Soma's health collector.",
)
def stream_health_state(_request, context):
    """Yield telemetry frames until the consumer disconnects or shutdown."""
    stop = _health_stop
    while context.is_active() and not stop.is_set():
        yield _health_state()
        stop.wait(HEALTH_STREAM_INTERVAL_S)


def _stream_busy():
    return (
        _backend is not None
        and _backend.name == "hardware"
        and time.monotonic() - _last_stream < _backend.timeout
    )


def _on_velocity(msg):
    global _last_stream
    if not _active or _motion is not None:
        return
    try:
        cmd_vel_pub.publish(msg)
        _last_stream = (
            time.monotonic()
            if any((msg.linear.x, msg.linear.y, msg.angular.z))
            else -math.inf
        )
    except (ValueError, OSError, RuntimeError) as error:
        log.warning("velocity rejected: %s", error)
        _cancel_motion()


def _register_ros(runtime):
    global cmd_vel_pub
    from geometry_msgs.msg import Twist
    from nav_msgs.msg import Odometry

    ros = RosBackend.get()
    node = ros.node
    session = _resources

    def guard(callback):
        def receive(msg):
            with _odom_cv:
                if session is _resources:
                    callback(msg)

        return receive

    def subscribe(msg_type, topic, callback, qos="best_effort"):
        sub = ros.create_subscription(msg_type, topic, guard(callback), qos=qos)
        session.callback(node.destroy_subscription, sub)

    if runtime.backend == "simulation":
        cmd_vel_pub = ros.create_publisher(
            Twist, runtime.twist_in_topic, qos="reliable"
        )
        session.callback(node.destroy_publisher, cmd_vel_pub)
        subscribe(Odometry, runtime.odom_topic, _on_odom)
        return

    from sensor_msgs.msg import CameraInfo, Imu, PointCloud2

    # Hardware has a single writer. Bounded moves never loop through the ROS input.
    cmd_vel_pub = _backend
    _backend.feedback = Feedback(
        ros, session, runtime, guard(_on_status), guard(_on_odom)
    )
    subscribe(Twist, runtime.twist_in_topic, _on_velocity, qos=1)
    types = {"PointCloud2": PointCloud2, "Imu": Imu, "CameraInfo": CameraInfo}
    for component, spec in runtime.raw.get("health_topics", {}).items():
        subscribe(types[spec["type"]], spec["topic"], partial(_mark_sensor, component))


@lite3_quadruped.on_init
def init(cfg):
    global _config
    with _lifecycle:
        if _backend is not None:
            return Err("Lite3 already active")
        _config = None
        try:
            runtime = parse_config(cfg)
            if runtime.backend == "hardware" and not runtime.raw.get("target_ip"):
                return Err("hardware requires an explicit target_ip")
            lite3_quadruped.declare_ros2_topic(
                "robonix/primitive/chassis/twist_in",
                runtime.twist_in_topic,
                qos="reliable",
            )
            lite3_quadruped.declare_ros2_topic(
                "robonix/primitive/chassis/odom", runtime.odom_topic, qos="reliable"
            )
            _config = runtime
        except (TypeError, ValueError, RuntimeError) as error:
            return Err(f"Lite3 configuration failed: {error}")
        return Ok()


@lite3_quadruped.on_activate
def activate():
    global _backend, _active, _health_stop
    with _lifecycle:
        if _config is None:
            return Err("Lite3 not initialized")
        try:
            if not _active:
                _backend = create_backend(_config)
                log.info("selected backend=%s", _backend.name)
                _register_ros(_config)
                _backend.prepare()
                if not _backend.wait_ready():
                    return Deferred(f"{_backend.name} feedback unavailable")
            try:
                _backend.verify_activity()
            except (OSError, RuntimeError) as error:
                if _active:
                    _deactivate()
                return Deferred(str(error))
            if not _active:
                _backend.activate()
                _health_stop = threading.Event()
                with _odom_cv:
                    _active = True
            return Ok()
        except Exception as error:
            log.exception("Lite3 activation failed")
            _deactivate()
            return Err(str(error))
        finally:
            if not _active:
                _release()


def _cancel_motion():
    global _motion
    _motion = None
    _odom_cv.notify_all()
    try:
        from geometry_msgs.msg import Twist

        cmd_vel_pub.publish(Twist())
    except Exception:
        log.exception("failed to publish stop command")


def _deactivate():
    global _active
    with _odom_cv:
        if _active:
            _active = False
            _cancel_motion()


def _release():
    global _backend, cmd_vel_pub, _resources, _status_seen, _last_stream
    global _odom_yaw, _odom_stamp, _sim_stamp
    failed = False
    _health_stop.set()
    with _odom_cv:
        resources, _resources = _resources, ExitStack()
        cmd_vel_pub = None
        _last_stream = -math.inf
        _odom_yaw = _sim_stamp = None
        _odom_stamp = 0.0
    with _status_lock:
        _status.clear()
        _status_seen = 0.0
    with _sensor_lock:
        _sensor_seen.clear()
    if _backend is not None:
        try:
            _backend.shutdown()
        except Exception:
            failed = True
            log.exception("backend shutdown failed")
        _backend = None
    try:
        resources.close()
    except Exception:
        failed = True
        log.exception("ROS cleanup failed")
    return Err("Lite3 backend cleanup failed") if failed else Ok()


def _interrupt_posture():
    # Block new dispatches before waiting for the lifecycle lock.
    backend = _backend
    if backend is not None and backend.name == "hardware":
        backend.interrupt_posture()


@lite3_quadruped.on_deactivate
def deactivate():
    _interrupt_posture()
    with _lifecycle:
        _deactivate()
        return _release()


@lite3_quadruped.on_shutdown
def shutdown():
    global _config
    _interrupt_posture()
    with _lifecycle:
        _deactivate()
        _config = None
        return _release()


if __name__ == "__main__":
    lite3_quadruped.run()

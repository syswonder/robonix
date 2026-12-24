# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import json
import logging
import math
import os
import queue
import threading
import time
from dataclasses import dataclass
from pathlib import Path

import yaml
from geometry_msgs.msg import Pose as RosPose
from robonix_api import Err, Ok, Primitive
from sensor_msgs.msg import JointState as RosJointState
from std_msgs.msg import Empty as RosEmpty

from arm7aix import Arm7Aix, Pose
from arm7aix.motor.damiao import motor_status_name


JOINT_STATES = "robonix/primitive/arm/joint_states"
END_POSE = "robonix/primitive/arm/end_pose"
JOINT_COMMAND = "robonix/primitive/arm/joint_command"
POS_COMMAND = "robonix/primitive/arm/pos_command"
JOINT_ENABLE = "robonix/primitive/arm/joint_enable"
JOINT_DISABLE = "robonix/primitive/arm/joint_disable"


@dataclass(frozen=True)
class _MotionCommand:
    kind: str
    target: tuple[float, ...] | Pose
    received_monotonic: float
    generation: int

provider = Primitive(
    id=os.environ.get("RBNX_INSTANCE_NAME", "arm7aix_controller"),
    namespace="robonix/primitive/arm",
)
logger = logging.getLogger("arm7aix_controller")

settings: dict = {}
sdk: Arm7Aix | None = None
active = False
last_arm_state = None  # Latest state polling result, used for motion diagnostics
ros_bound = False
hardware_lock = threading.RLock()
state_stop = threading.Event()
state_thread: threading.Thread | None = None
command_stop = threading.Event()
command_thread: threading.Thread | None = None
motion_active = threading.Event()
motion_ready = False
command_queue: queue.Queue[_MotionCommand] = queue.Queue(maxsize=1)
command_queue_lock = threading.Lock()
command_error_lock = threading.Lock()
command_error_last: dict[str, float] = {}
sdk_config_path: Path | None = None
joint_names: tuple[str, ...] = ()
joint_limits: dict[str, tuple[float, float]] = {}
pose_frame = "base_link"
joint_command_subscription = None
pos_command_subscription = None
joint_enable_subscription = None
joint_disable_subscription = None
command_generation = 0
motor_control_lock = threading.Lock()
diagnostic_history_lock = threading.Lock()
motor_temperature_warning_c = 80.0
motor_temperature_critical_c = 100.0
feedback_timeout_s = 0.5
pos_vel_feedback_timeout_s = 0.5
last_sdk_fault: str | None = None
last_motor_fault_codes: dict[str, int] = {}
last_temperature_levels: dict[str, int] = {}
last_limit_joints: set[str] = set()
last_disabled_joints: set[str] = set()
last_stale_feedback_joints: set[str] = set()


def _resolve_config_path(value: str) -> Path:
    path = Path(value).expanduser()
    if path.is_absolute():
        return path.resolve()

    # The repository root is the primitive package: main.py -> arm7aix_controller
    # -> package root. Resolve the bundled default config from the package first.
    roots: list[Path] = [Path(__file__).resolve().parents[1]]
    for variable in ("ROBONIX_DEPLOY_DIR", "RBNX_INVOCATION_CWD", "RBNX_PACKAGE_ROOT"):
        value_from_env = os.environ.get(variable, "").strip()
        if value_from_env:
            root = Path(value_from_env).expanduser().resolve()
            if root not in roots:
                roots.append(root)

    candidates = [(root / path).resolve() for root in roots]
    for candidate in candidates:
        if candidate.is_file():
            return candidate
    return candidates[0]


def _positive_finite(cfg: dict, key: str, default: float) -> float:
    value = cfg.get(key, default)
    if isinstance(value, bool):
        raise ValueError(f"config.{key} must be a positive finite number")
    value = float(value)
    if not math.isfinite(value) or value <= 0.0:
        raise ValueError(f"config.{key} must be a positive finite number")
    return value


def _log_command_warning(key: str, message: str, *args) -> None:
    now = time.monotonic()
    with command_error_lock:
        last = command_error_last.get(key, 0.0)
        if now - last < 5.0:
            return
        command_error_last[key] = now
    logger.warning(message, *args)


def _enqueue_motion(kind: str, target: tuple[float, ...] | Pose) -> None:
    replaced = False
    with hardware_lock:
        if not active:
            return
        with command_queue_lock:
            command = _MotionCommand(
                kind,
                target,
                time.monotonic(),
                command_generation,
            )
            try:
                command_queue.put_nowait(command)
            except queue.Full:
                try:
                    command_queue.get_nowait()
                except queue.Empty:
                    pass
                command_queue.put_nowait(command)
                replaced = True
    logger.info(
        "command queued: kind=%s target=%s",
        kind,
        json.dumps(_target_for_log(target), ensure_ascii=False),
    )
    if replaced:
        _log_command_warning(
            "command_replaced",
            "motion command received while busy; replaced the pending target with the newest one",
        )


def _invalidate_pending_motion_commands() -> int:
    """Discard queued targets and invalidate any target already taken by the worker."""
    global command_generation
    with command_queue_lock:
        command_generation += 1
        discarded = 0
        while True:
            try:
                command_queue.get_nowait()
                discarded += 1
            except queue.Empty:
                return discarded


def _motion_command_is_current(command: _MotionCommand) -> bool:
    with command_queue_lock:
        return command.generation == command_generation


# -- Motion diagnostics logging (read-only statistics; does not affect control) --------------------------------
_RUNTIME_DIAG_KEYS = (
    "feedback_ticks",
    "feedback_errors",
    "feedback_overruns",
    "feedback_recent_max_interval_s",
    "feedback_max_jitter_s",
    "pos_vel_tx_frames",
    "pos_vel_tx_failures",
    "pos_vel_tx_age_s",
    "watchdog_trips",
    "max_following_error_rad",
    "max_feedback_velocity_rad_s",
    "feedback_timeout_streak",
    "task_state",
)
_TX_COUNTER_KEYS = (
    "pos_vel_tx_frames",
    "pos_vel_tx_failures",
    "feedback_overruns",
    "watchdog_trips",
)
_TRANSPORT_DIAG_KEYS = (
    "serial_tx_max_write_s",
    "serial_tx_failures",
    "tx_queue_depth",
    "tx_queue_max_depth",
    "tx_queue_dropped",
    "rx_max_loop_interval_s",
    "rx_parse_errors",
    "serial_low_latency_enabled",
)


def _json_safe(value):
    if value is None or isinstance(value, (bool, int, float, str)):
        return value
    return str(value)


def _target_for_log(target):
    if isinstance(target, Pose):
        return {
            "type": "pose",
            "position": [round(float(target.x), 6), round(float(target.y), 6), round(float(target.z), 6)],
            "quaternion_xyzw": [round(float(value), 6) for value in target.quaternion_xyzw],
        }
    return [round(float(value), 6) for value in target]


def _transport_diagnostics(current):
    try:
        transport = getattr(current, "_transport", None)
        getter = getattr(transport, "diagnostics", None)
        raw = dict(getter()) if callable(getter) else {}
    except Exception:  # noqa: BLE001 - diagnostics must never affect motion
        return {}
    return {key: _json_safe(raw.get(key)) for key in _TRANSPORT_DIAG_KEYS if key in raw}


def _diagnostics_snapshot(current):
    state = last_arm_state
    diagnostics = getattr(state, "diagnostics", None) if state is not None else None
    runtime = {}
    if diagnostics is not None:
        runtime = {
            key: _json_safe(getattr(diagnostics, key, None)) for key in _RUNTIME_DIAG_KEYS
        }
    return {"runtime": runtime, "transport": _transport_diagnostics(current)}


def _log_motion_diagnostics(phase, command, *, elapsed=None, error=None, start_snapshot=None):
    """Print one JSON line at each motion start/end to compare chat and direct dispatch."""
    try:
        with hardware_lock:
            current = sdk if active else None
        if current is None:
            return
        snapshot = _diagnostics_snapshot(current)
        runtime = dict(snapshot["runtime"])
        if start_snapshot is not None:
            for key in _TX_COUNTER_KEYS:
                before = start_snapshot["runtime"].get(key)
                after = runtime.get(key)
                if isinstance(before, (int, float)) and isinstance(after, (int, float)):
                    runtime[key + "_delta"] = after - before
        payload = {
            "phase": phase,
            "kind": command.kind,
            "target": _target_for_log(command.target),
            "queue_age_s": round(time.monotonic() - command.received_monotonic, 4),
            "elapsed_s": None if elapsed is None else round(elapsed, 4),
            "error": error,
            "runtime": runtime,
            "transport": snapshot["transport"],
        }
        logger.info(
            "motion-diagnostics %s",
            json.dumps(payload, ensure_ascii=False, sort_keys=True),
        )
    except Exception:  # noqa: BLE001 - diagnostics must never affect motion
        logger.debug("motion diagnostics logging failed", exc_info=True)


def _active_sdk_for_control(action: str) -> Arm7Aix | None:
    with hardware_lock:
        current = sdk if active else None
    if current is None:
        logger.error("%s rejected: ARM7AIX controller is not active", action)
    return current


def _on_joint_enable(_message: RosEmpty) -> None:
    """Enable all seven joints in POS_VEL while holding their measured positions."""
    global motion_ready
    with motor_control_lock:
        current = _active_sdk_for_control("joint_enable")
        if current is None:
            return
        with hardware_lock:
            with command_queue_lock:
                pending_motion = not command_queue.empty()
            busy = motion_active.is_set() or pending_motion
        if busy:
            logger.error("joint_enable rejected: a motion command is active or pending")
            return
        try:
            current.enable_pos_vel()
            motion_ready = True
            logger.info("joint_enable completed: all seven joints enabled in POS_VEL")
        except Exception as exc:  # noqa: BLE001 - report the hardware/configuration reason
            logger.error("joint_enable failed: %s", exc, exc_info=True)


def _on_joint_disable(_message: RosEmpty) -> None:
    """Cancel queued/current motion, then disable all seven drives."""
    global motion_ready
    discarded = _invalidate_pending_motion_commands()
    current = _active_sdk_for_control("joint_disable")
    if current is None:
        return
    with motor_control_lock:
        try:
            current.disable()
            motion_ready = False
            logger.info(
                "joint_disable completed: all seven drives disabled; discarded %d pending target(s)",
                discarded,
            )
        except Exception as exc:  # noqa: BLE001 - report disable/communication failures
            logger.error("joint_disable failed: %s", exc, exc_info=True)


def _on_joint_command(message: RosJointState) -> None:
    try:
        names = tuple(str(name) for name in message.name)
        if len(names) != len(joint_names) or len(set(names)) != len(names):
            raise ValueError("name must contain each of the seven configured joints exactly once")
        if set(names) != set(joint_names):
            raise ValueError(f"name must match the configured joints {joint_names}")
        if len(message.position) != len(names):
            raise ValueError("position must contain one radian value for each name")
        if message.velocity or message.effort:
            raise ValueError("only JointState.position is supported; velocity and effort must be empty")

        positions_by_name = {
            name: float(value) for name, value in zip(names, message.position)
        }
        target = tuple(positions_by_name[name] for name in joint_names)
        for name, value in zip(joint_names, target):
            if not math.isfinite(value):
                raise ValueError(f"{name} position must be finite")
            lower, upper = joint_limits[name]
            if value < lower or value > upper:
                boundary = "q_min" if value < lower else "q_max"
                bound = lower if value < lower else upper
                exceeded_by = lower - value if value < lower else value - upper
                raise ValueError(
                    f"{name} target={value:+.6f} rad exceeds {boundary}={bound:+.6f} rad "
                    f"(allowed [{lower:+.6f}, {upper:+.6f}] rad; "
                    f"exceeded by {exceeded_by:.6f} rad)"
                )
        _enqueue_motion("joint", target)
    except Exception as exc:  # noqa: BLE001 - malformed external commands must not stop telemetry
        _log_command_warning("joint_command", "rejected joint_command: %s", exc)


def _on_pos_command(message: RosPose) -> None:
    try:
        position = (
            float(message.position.x),
            float(message.position.y),
            float(message.position.z),
        )
        quaternion = (
            float(message.orientation.x),
            float(message.orientation.y),
            float(message.orientation.z),
            float(message.orientation.w),
        )
        if not all(math.isfinite(value) for value in (*position, *quaternion)):
            raise ValueError("position and quaternion values must be finite")
        if math.sqrt(sum(value * value for value in quaternion)) < 1e-12:
            raise ValueError("orientation quaternion must be nonzero")
        _enqueue_motion("pos", Pose.from_quaternion(position, quaternion))
    except Exception as exc:  # noqa: BLE001 - malformed external commands must not stop telemetry
        _log_command_warning("pos_command", "rejected pos_command: %s", exc)


def _clear_command_queue() -> None:
    with command_queue_lock:
        while True:
            try:
                command_queue.get_nowait()
            except queue.Empty:
                return


def _run_motion_commands() -> None:
    global motion_ready

    while not command_stop.is_set():
        try:
            command = command_queue.get(timeout=0.1)
        except queue.Empty:
            continue
        if command_stop.is_set():
            break

        with hardware_lock:
            current = sdk if active else None
        if current is None:
            continue

        motion_started = time.monotonic()
        start_snapshot = _diagnostics_snapshot(current)
        _log_motion_diagnostics("start", command)
        motion_active.set()
        try:
            with motor_control_lock:
                if not _motion_command_is_current(command):
                    logger.info("discarded stale %s target after joint_disable", command.kind)
                    continue
                if not motion_ready:
                    # Enabling is deferred until the first valid, explicit target.
                    current.enable_pos_vel()
                    motion_ready = True
                if not _motion_command_is_current(command):
                    current.disable()
                    motion_ready = False
                    logger.info("discarded stale %s target after joint_disable", command.kind)
                    continue

            with hardware_lock:
                if not active or sdk is not current:
                    continue
            if not _motion_command_is_current(command):
                continue

            if command.kind == "joint":
                assert isinstance(command.target, tuple)
                current.movej_pos_vel(
                    command.target,
                    joint_speed_rad_s=settings["joint_command_speed_rad_s"],
                    wait=True,
                )
            else:
                assert isinstance(command.target, Pose)
                current.movep_pos_vel(
                    command.target,
                    linear_speed_m_s=settings["pos_command_linear_speed_m_s"],
                    wait=True,
                )
            motion_elapsed = time.monotonic() - motion_started
            logger.info(
                "completed %s command received %.3f seconds ago (motion %.3fs)",
                command.kind,
                time.monotonic() - command.received_monotonic,
                motion_elapsed,
            )
            _log_motion_diagnostics(
                "end",
                command,
                elapsed=motion_elapsed,
                start_snapshot=start_snapshot,
            )
        except Exception as exc:  # noqa: BLE001 - include reason in structured Robonix logs
            _log_motion_diagnostics(
                "end",
                command,
                elapsed=time.monotonic() - motion_started,
                error=str(exc),
                start_snapshot=start_snapshot,
            )
            if _motion_command_is_current(command):
                logger.error("ARM7AIX %s command failed: %s", command.kind, exc, exc_info=True)
            else:
                logger.info("ARM7AIX %s command cancelled by joint_disable: %s", command.kind, exc)
        finally:
            motion_active.clear()


def _stamp_now(header) -> None:
    # ROS 2 header timestamp in Unix time; SDK feedback age remains available
    # only inside ARM7AIX diagnostics and is not encoded by JointState.
    stamp_ns = time.time_ns()
    header.stamp.sec = stamp_ns // 1_000_000_000
    header.stamp.nanosec = stamp_ns % 1_000_000_000


def _reset_runtime_diagnostic_history() -> None:
    global last_sdk_fault
    with diagnostic_history_lock:
        last_sdk_fault = None
        last_motor_fault_codes.clear()
        last_temperature_levels.clear()
        last_limit_joints.clear()
        last_disabled_joints.clear()
        last_stale_feedback_joints.clear()


def _log_runtime_diagnostics(arm_state) -> None:
    """Log fault transitions from SDK state without repeating every poll cycle."""
    global last_sdk_fault
    with diagnostic_history_lock:
        fault = arm_state.fault
        if fault != last_sdk_fault:
            if fault:
                logger.error("ARM7AIX SDK fault latched: %s", fault)
            elif last_sdk_fault:
                logger.info("ARM7AIX SDK fault cleared: %s", last_sdk_fault)
            last_sdk_fault = fault

        joints = arm_state.joints
        if joints is None:
            return

        mos_temperatures = getattr(joints, "mos_temperature_c", ())
        coil_temperatures = getattr(joints, "coil_temperature_c", ())
        motor_statuses = getattr(joints, "motor_status", ())
        motor_enabled = getattr(joints, "motor_enabled", ())
        feedback_ages = getattr(joints, "feedback_age_s", ())

        current_motor_faults: dict[str, int] = {}
        current_temperature_levels: dict[str, int] = {}
        current_limit_joints: set[str] = set()
        current_disabled_joints: set[str] = set()
        current_stale_joints: set[str] = set()

        for index, name in enumerate(joints.names):
            status = (
                motor_statuses[index]
                if index < len(motor_statuses)
                else None
            )
            if status is not None:
                status = int(status) & 0x0F
                if status not in (0x0, 0x1):
                    current_motor_faults[name] = status
                    if last_motor_fault_codes.get(name) != status:
                        details = [f"status=0x{status:X} ({motor_status_name(status)})"]
                        if status in (0x8, 0x9):
                            details.append(
                                "U2CAN feedback contains no numeric bus-voltage measurement"
                            )
                        temperatures = []
                        if index < len(mos_temperatures) and mos_temperatures[index] is not None:
                            temperatures.append(f"MOS={float(mos_temperatures[index]):.1f}°C")
                        if index < len(coil_temperatures) and coil_temperatures[index] is not None:
                            temperatures.append(f"coil={float(coil_temperatures[index]):.1f}°C")
                        if temperatures:
                            details.append("temperature " + ", ".join(temperatures))
                        logger.error("motor protection: %s: %s", name, "; ".join(details))
                elif name in last_motor_fault_codes:
                    logger.info(
                        "motor protection cleared: %s status=0x%X (%s)",
                        name,
                        last_motor_fault_codes[name],
                        motor_status_name(last_motor_fault_codes[name]),
                    )

            readings = []
            if index < len(mos_temperatures) and mos_temperatures[index] is not None:
                readings.append(("MOS", float(mos_temperatures[index])))
            if index < len(coil_temperatures) and coil_temperatures[index] is not None:
                readings.append(("coil", float(coil_temperatures[index])))
            peak_temperature = max((value for _, value in readings), default=None)
            level = 0
            if peak_temperature is not None:
                if peak_temperature >= motor_temperature_critical_c:
                    level = 2
                elif peak_temperature >= motor_temperature_warning_c:
                    level = 1
            if level:
                current_temperature_levels[name] = level
            previous_level = last_temperature_levels.get(name, 0)
            if level != previous_level:
                values = ", ".join(f"{sensor}={value:.1f}°C" for sensor, value in readings)
                if level == 2:
                    logger.error(
                        "motor temperature critical: %s %s; critical threshold=%.1f°C",
                        name,
                        values,
                        motor_temperature_critical_c,
                    )
                elif level == 1:
                    logger.warning(
                        "motor temperature warning: %s %s; warning threshold=%.1f°C",
                        name,
                        values,
                        motor_temperature_warning_c,
                    )
                else:
                    logger.info("motor temperature returned below warning threshold: %s", name)

            if index < len(motor_enabled) and motor_enabled[index] is False:
                # An intentional joint_disable sets the SDK's enabled intent false.
                # Report feedback-disabled joints only while the arm should be active.
                if arm_state.enabled:
                    current_disabled_joints.add(name)
                    if name not in last_disabled_joints:
                        status_text = (
                            "unknown" if status is None
                            else f"0x{status:X} ({motor_status_name(status)})"
                        )
                        logger.error(
                            "unexpected disabled motor feedback: %s status=%s",
                            name,
                            status_text,
                        )

            if index < len(feedback_ages):
                age = float(feedback_ages[index])
                timeout = (
                    pos_vel_feedback_timeout_s
                    if str(arm_state.mode).upper() == "POS_VEL"
                    else feedback_timeout_s
                )
                if math.isfinite(age) and age > timeout:
                    current_stale_joints.add(name)
                    if name not in last_stale_feedback_joints:
                        logger.warning(
                            "stale motor feedback: %s age=%.3fs exceeds %.3fs timeout",
                            name,
                            age,
                            timeout,
                        )

            if index < len(joints.positions):
                measured = float(joints.positions[index])
                lower, upper = joint_limits[name]
                if math.isfinite(measured) and (measured < lower or measured > upper):
                    current_limit_joints.add(name)
                    if name not in last_limit_joints:
                        if measured < lower:
                            boundary, bound, delta = "q_min", lower, lower - measured
                        else:
                            boundary, bound, delta = "q_max", upper, measured - upper
                        logger.error(
                            "measured joint limit exceeded: %s=%.6f rad %s=%.6f rad; "
                            "allowed [%.6f, %.6f] rad; exceeded by %.6f rad",
                            name,
                            measured,
                            boundary,
                            bound,
                            lower,
                            upper,
                            delta,
                        )

        for name in last_disabled_joints - current_disabled_joints:
            logger.info("motor enabled feedback restored: %s", name)
        for name in last_stale_feedback_joints - current_stale_joints:
            logger.info("motor feedback freshness restored: %s", name)
        for name in last_limit_joints - current_limit_joints:
            logger.info("measured joint position returned within limits: %s", name)

        last_motor_fault_codes.clear()
        last_motor_fault_codes.update(current_motor_faults)
        last_temperature_levels.clear()
        last_temperature_levels.update(current_temperature_levels)
        last_disabled_joints.clear()
        last_disabled_joints.update(current_disabled_joints)
        last_stale_feedback_joints.clear()
        last_stale_feedback_joints.update(current_stale_joints)
        last_limit_joints.clear()
        last_limit_joints.update(current_limit_joints)


def _publish_joint_states() -> None:
    global last_arm_state
    period = float(settings["state_period_sec"])
    last_error_log = 0.0

    while not state_stop.wait(period):
        with hardware_lock:
            current = sdk if active else None
        if current is None:
            continue

        try:
            arm_state = current.get_state()
            last_arm_state = arm_state
            _log_runtime_diagnostics(arm_state)
            state = arm_state.joints
            if state is None:
                raise RuntimeError(f"SDK returned no joint feedback; fault={arm_state.fault!r}")
            arrays = (state.positions, state.velocities, state.torques)
            if (
                tuple(state.names) != joint_names
                or any(len(values) != 7 for values in arrays)
                or any(not math.isfinite(float(value)) for values in arrays for value in values)
            ):
                raise RuntimeError("SDK returned invalid or incomplete seven-axis feedback")

            joint_msg = RosJointState()
            _stamp_now(joint_msg.header)
            joint_msg.name = list(state.names)
            joint_msg.position = list(state.positions)
            joint_msg.velocity = list(state.velocities)
            # JointState.effort uses Nm for these revolute joints.
            joint_msg.effort = list(state.torques)
            provider.emit(JOINT_STATES, joint_msg)

            # Use the same measured joint snapshot for a mutually consistent pose.
            pose = current.forward_kinematics_pose(state.positions)
            pose_msg = RosPose()
            pose_msg.position.x, pose_msg.position.y, pose_msg.position.z = pose.position
            (
                pose_msg.orientation.x,
                pose_msg.orientation.y,
                pose_msg.orientation.z,
                pose_msg.orientation.w,
            ) = pose.quaternion_xyzw
            provider.emit(END_POSE, pose_msg)
        except Exception as exc:  # noqa: BLE001 - keep telemetry alive across transient bus errors
            now = time.monotonic()
            if now - last_error_log >= 5.0:
                logger.warning("failed to publish ARM7AIX feedback: %s", exc, exc_info=True)
                last_error_log = now


@provider.on_init
def on_init(cfg: dict):
    global sdk_config_path, joint_names, joint_limits, pose_frame, ros_bound
    global motor_temperature_warning_c, motor_temperature_critical_c
    global feedback_timeout_s, pos_vel_feedback_timeout_s
    global joint_command_subscription, pos_command_subscription
    global joint_enable_subscription, joint_disable_subscription

    try:
        settings.clear()
        settings.update(cfg or {})
        sdk_config_path = _resolve_config_path(str(settings.get("sdk_config", "config/arm7aix.yaml")))
        if not sdk_config_path.is_file():
            raise ValueError(f"ARM7AIX config file not found: {sdk_config_path}")

        with sdk_config_path.open("r", encoding="utf-8") as stream:
            arm_config = yaml.safe_load(stream)
        if not isinstance(arm_config, dict):
            raise ValueError("ARM7AIX config must contain a YAML mapping")

        safety = arm_config.get("safety", {})
        if not isinstance(safety, dict):
            raise ValueError("config.safety must be a mapping")
        motor_temperature_warning_c = float(safety.get("motor_temperature_warning_c", 80.0))
        motor_temperature_critical_c = float(safety.get("motor_temperature_critical_c", 100.0))
        transport_config = arm_config.get("transport", {})
        if not isinstance(transport_config, dict):
            raise ValueError("config.transport must be a mapping")
        feedback_timeout_s = float(transport_config.get("feedback_timeout_s", 0.5))
        pos_vel_feedback_timeout_s = float(
            transport_config.get("pos_vel_feedback_timeout_s", feedback_timeout_s)
        )

        motors = arm_config.get("motors")
        if not isinstance(motors, dict) or len(motors) != 7:
            raise ValueError("ARM7AIX config must define exactly seven motors")
        joint_names = tuple(str(name) for name in motors)
        if len(set(joint_names)) != 7 or any(not name for name in joint_names):
            raise ValueError("ARM7AIX motor/joint names must be seven unique non-empty strings")
        joint_limits.clear()
        for name, motor in motors.items():
            limits = motor.get("limits")
            if not isinstance(limits, dict):
                raise ValueError(f"config.motors.{name}.limits must be a mapping")
            lower = float(limits["q_min"])
            upper = float(limits["q_max"])
            if not math.isfinite(lower) or not math.isfinite(upper) or lower >= upper:
                raise ValueError(f"config.motors.{name} has invalid position limits")
            joint_limits[str(name)] = (lower, upper)

        kinematics = arm_config.get("kinematics")
        if not isinstance(kinematics, dict) or not kinematics.get("base_link"):
            raise ValueError("ARM7AIX config must define kinematics.base_link")
        pose_frame = str(settings.get("pose_frame", kinematics["base_link"])).strip()
        if pose_frame != str(kinematics["base_link"]):
            raise ValueError(
                "config.pose_frame must match kinematics.base_link because Pose has no frame_id"
            )

        settings["state_period_sec"] = _positive_finite(settings, "state_period_sec", 0.05)
        settings["feedback_timeout_sec"] = _positive_finite(settings, "feedback_timeout_sec", 2.0)
        settings["state_topic"] = str(settings.get("state_topic", "/arm7aix/joint_states"))
        settings["end_pose_topic"] = str(settings.get("end_pose_topic", "/arm7aix/end_pose"))
        settings["joint_command_topic"] = str(
            settings.get("joint_command_topic", "/arm7aix/joint_command")
        )
        settings["pos_command_topic"] = str(
            settings.get("pos_command_topic", "/arm7aix/pos_command")
        )
        settings["joint_enable_topic"] = str(
            settings.get("joint_enable_topic", "/arm7aix/joint_enable")
        )
        settings["joint_disable_topic"] = str(
            settings.get("joint_disable_topic", "/arm7aix/joint_disable")
        )
        settings["joint_command_speed_rad_s"] = _positive_finite(
            settings, "joint_command_speed_rad_s", 0.5
        )
        # Accept existing deployment overrides while migrating to the explicit key.
        if "pos_command_speed_m_s" in settings:
            logger.warning(
                "config.pos_command_speed_m_s is deprecated; use "
                "pos_command_linear_speed_m_s (the new key takes precedence)"
            )
            if "pos_command_linear_speed_m_s" not in settings:
                settings["pos_command_linear_speed_m_s"] = settings["pos_command_speed_m_s"]
        settings["pos_command_linear_speed_m_s"] = _positive_finite(
            settings, "pos_command_linear_speed_m_s", 0.15
        )
        for topic_key in (
            "state_topic",
            "end_pose_topic",
            "joint_command_topic",
            "pos_command_topic",
            "joint_enable_topic",
            "joint_disable_topic",
        ):
            if not settings[topic_key].startswith("/"):
                raise ValueError(f"config.{topic_key} must be an absolute ROS 2 topic name")

        if not ros_bound:
            provider.create_publisher(
                JOINT_STATES,
                topic=settings["state_topic"],
                msg_type=RosJointState,
                qos="best_effort",
                description="Measured ARM7AIX joint state: position rad, velocity rad/s, effort Nm.",
            )
            provider.create_publisher(
                END_POSE,
                topic=settings["end_pose_topic"],
                msg_type=RosPose,
                qos="best_effort",
                description=f"Measured tool pose in the {pose_frame} frame; position m, quaternion xyzw.",
            )
            joint_command_subscription = provider.create_subscription(
                JOINT_COMMAND,
                topic=settings["joint_command_topic"],
                msg_type=RosJointState,
                callback=_on_joint_command,
                qos=1,
            )
            pos_command_subscription = provider.create_subscription(
                POS_COMMAND,
                topic=settings["pos_command_topic"],
                msg_type=RosPose,
                callback=_on_pos_command,
                qos=1,
            )
            joint_enable_subscription = provider.create_subscription(
                JOINT_ENABLE,
                topic=settings["joint_enable_topic"],
                msg_type=RosEmpty,
                callback=_on_joint_enable,
                qos=1,
            )
            joint_disable_subscription = provider.create_subscription(
                JOINT_DISABLE,
                topic=settings["joint_disable_topic"],
                msg_type=RosEmpty,
                callback=_on_joint_disable,
                qos=1,
            )
            ros_bound = True
        return Ok()
    except Exception as exc:  # noqa: BLE001 - report configuration failure to lifecycle driver
        logger.error("invalid ARM7AIX primitive configuration: %s", exc, exc_info=True)
        return Err(f"invalid ARM7AIX primitive configuration: {exc}")


@provider.on_activate
def on_activate():
    global sdk, active, state_thread, command_thread, motion_ready

    with hardware_lock:
        if active:
            return Ok()

    candidate: Arm7Aix | None = None
    try:
        assert sdk_config_path is not None
        candidate = Arm7Aix(sdk_config_path)
        candidate.connect()
        candidate.wait_for_feedback(timeout=settings["feedback_timeout_sec"])

        with hardware_lock:
            sdk = candidate
            active = True
        _invalidate_pending_motion_commands()
        _reset_runtime_diagnostic_history()
        command_stop.clear()
        motion_active.clear()
        motion_ready = False
        state_stop.clear()
        state_thread = threading.Thread(
            target=_publish_joint_states,
            name="arm7aix-state-publisher",
            daemon=True,
        )
        state_thread.start()
        command_thread = threading.Thread(
            target=_run_motion_commands,
            name="arm7aix-motion-command-worker",
            daemon=True,
        )
        command_thread.start()
        logger.info(
            "ARM7AIX connected on %s; publishing feedback in %s; motion is enabled only after a valid command",
            _read_serial_port(),
            pose_frame,
        )
        return Ok()
    except Exception as exc:  # noqa: BLE001
        logger.error("failed to connect to ARM7AIX: %s", exc, exc_info=True)
        state_stop.set()
        command_stop.set()
        _clear_command_queue()
        if state_thread is not None:
            state_thread.join(timeout=max(2.0, float(settings.get("state_period_sec", 0.05)) * 4.0))
        if command_thread is not None:
            command_thread.join(timeout=1.0)
        if candidate is not None:
            try:
                candidate.close()
            except Exception:
                logger.exception("failed to close ARM7AIX after activation error")
        with hardware_lock:
            if sdk is candidate:
                sdk = None
            active = False
        return Err(f"failed to connect to ARM7AIX: {exc}")


def _read_serial_port() -> str:
    try:
        with sdk_config_path.open("r", encoding="utf-8") as stream:  # type: ignore[union-attr]
            config = yaml.safe_load(stream)
        return str(config["transport"]["port"])
    except Exception:  # noqa: BLE001
        return "configured U2CAN port"


def _deactivate():
    global sdk, active, state_thread, command_thread, motion_ready

    with hardware_lock:
        active = False
        current = sdk
        state_worker = state_thread
        motion_worker = command_thread
    state_stop.set()
    command_stop.set()
    _invalidate_pending_motion_commands()

    if current is not None and motion_active.is_set():
        try:
            current.stop()
        except Exception as exc:  # noqa: BLE001 - fall back to the SDK's software hold
            logger.exception("graceful stop failed during provider deactivation")
            try:
                current.emergency_stop()
            except Exception as stop_exc:  # noqa: BLE001
                return Err(
                    "could not stop ARM7AIX motion during provider deactivation: "
                    f"{exc}; software emergency stop also failed: {stop_exc}; "
                    "keeping the serial transport open"
                )

    if motion_worker is not None:
        motion_worker.join(
            timeout=max(10.0, float(settings.get("feedback_timeout_sec", 2.0)) + 5.0)
        )
        if motion_worker.is_alive():
            return Err("motion command worker did not stop; keeping the serial transport open")
        with hardware_lock:
            if command_thread is motion_worker:
                command_thread = None

    if state_worker is not None:
        state_worker.join(timeout=max(2.0, float(settings.get("state_period_sec", 0.05)) * 4.0))
        if state_worker.is_alive():
            return Err("joint-state worker did not stop; keeping the serial transport open")
        with hardware_lock:
            if state_thread is state_worker:
                state_thread = None

    if current is not None:
        try:
            # close() releases host resources and, by SDK contract, does not send
            # a motor-disable command. The controller intentionally leaves drive
            # state unchanged during deployment shutdown.
            current.close()
        except Exception as exc:  # noqa: BLE001
            return Err(f"failed to close ARM7AIX serial resources: {exc}")
        with hardware_lock:
            if sdk is current:
                sdk = None
    motion_ready = False
    logger.info("ARM7AIX provider deactivated; motion stopped if active; drives remain enabled")
    return Ok()


@provider.on_deactivate
def on_deactivate():
    return _deactivate()


@provider.on_shutdown
def on_shutdown():
    return _deactivate()


if __name__ == "__main__":
    provider.run()

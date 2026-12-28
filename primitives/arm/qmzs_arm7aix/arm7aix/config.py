# SPDX-License-Identifier: MulanPSL-2.0
from __future__ import annotations

import copy
import math
import os
import sys
import tempfile
from pathlib import Path
from threading import RLock
from typing import Any, Dict, Mapping

import yaml

from .errors import ConfigurationError


ROOT = Path(__file__).resolve().parents[1]
_SOURCE_CONFIG_PATH = ROOT / "config" / "arm7aix.yaml"
_WORKING_DIRECTORY_CONFIG_PATH = Path.cwd() / "config" / "arm7aix.yaml"
if _SOURCE_CONFIG_PATH.is_file():
    DEFAULT_CONFIG_PATH = _SOURCE_CONFIG_PATH
elif _WORKING_DIRECTORY_CONFIG_PATH.is_file():
    DEFAULT_CONFIG_PATH = _WORKING_DIRECTORY_CONFIG_PATH
else:
    DEFAULT_CONFIG_PATH = Path(sys.prefix) / "config" / "arm7aix.yaml"
JOINT_NAMES = tuple(f"joint{i}" for i in range(1, 8))
MOTOR_TYPES = {
    "DM3507", "DM4310", "DM4310_48V", "DM4340", "DM4340_48V", "DM6006",
    "DM6248", "DM8006", "DM8009", "DM10010L", "DM10010", "DMH3510",
    "DMH6215", "DMS3519", "DMG6220",
}
MOTOR_PROTOCOL_CAPS = {
    "DM3507": (12.566, 50.0, 5.0),
    "DM4310": (12.5, 30.0, 10.0),
    "DM4310_48V": (12.5, 50.0, 10.0),
    "DM4340": (12.5, 10.0, 28.0),
    "DM4340_48V": (12.5, 10.0, 28.0),
    "DM6006": (12.5, 45.0, 12.0),
    "DM6248": (12.566, 20.0, 120.0),
    "DM8006": (12.5, 45.0, 20.0),
    "DM8009": (12.5, 45.0, 54.0),
    "DM10010L": (12.5, 25.0, 200.0),
    "DM10010": (12.5, 20.0, 200.0),
    "DMH3510": (12.5, 280.0, 1.0),
    "DMH6215": (12.5, 45.0, 10.0),
    "DMS3519": (12.5, 2000.0, 2.0),
    "DMG6220": (12.5, 45.0, 10.0),
}
MOTOR_JOINT_TORQUE_RATINGS = {
    "DM6248": (30.0, 97.0),
    "DM4340_48V": (9.0, 27.0),
    "DM4310_48V": (3.5, 12.5),
}
MOTOR_MODEL_TYPES = {
    "DM6248": {"DM6248P"},
    "DM4340_48V": {"DM4340P_48V"},
    "DM4310_48V": {"DM4310P_48V"},
}


def _is_number(value: Any) -> bool:
    return isinstance(value, (int, float)) and not isinstance(value, bool) and math.isfinite(float(value))


def _mapping(value: Any, path: str) -> Mapping[str, Any]:
    if not isinstance(value, Mapping):
        raise ConfigurationError(f"{path} must be a mapping")
    return value


def _number(value: Any, path: str, *, minimum=None, maximum=None, strict_min=False):
    if not _is_number(value):
        raise ConfigurationError(f"{path} must be a finite number")
    value = float(value)
    if minimum is not None and (value <= minimum if strict_min else value < minimum):
        op = ">" if strict_min else ">="
        raise ConfigurationError(f"{path} must be {op} {minimum}")
    if maximum is not None and value > maximum:
        raise ConfigurationError(f"{path} must be <= {maximum}")
    return value


def _require_keys(value: Mapping[str, Any], required, path: str):
    missing = set(required) - set(value)
    unknown = set(value) - set(required)
    if missing:
        raise ConfigurationError(f"{path} is missing keys: {sorted(missing)}")
    if unknown:
        raise ConfigurationError(f"{path} has unsupported keys: {sorted(unknown)}")


def validate_config(config: Mapping[str, Any]) -> Dict[str, Any]:
    cfg = copy.deepcopy(dict(_mapping(config, "config")))
    _require_keys(cfg, {"version", "installation", "transport", "motors", "kinematics", "dynamics", "motion", "safety"}, "config")
    if not isinstance(cfg["version"], int) or isinstance(cfg["version"], bool) or cfg["version"] != 1:
        raise ConfigurationError("config.version must be 1")

    installation = _mapping(cfg["installation"], "installation")
    _require_keys(installation, {"base_rpy"}, "installation")
    if not isinstance(installation["base_rpy"], list) or len(installation["base_rpy"]) != 3:
        raise ConfigurationError("installation.base_rpy must contain roll, pitch and yaw in radians")
    for i, value in enumerate(installation["base_rpy"]):
        _number(value, f"installation.base_rpy[{i}]")

    transport = _mapping(cfg["transport"], "transport")
    _require_keys(transport, {
        "port", "serial_baudrate", "serial_data_bits", "serial_parity", "serial_stop_bits", "can_bitrate",
        "read_timeout_s", "loop_hz", "feedback_timeout_s",
        "pos_vel_feedback_timeout_s", "status_refresh_interval_s",
        "tx_watchdog_timeout_s", "command_repeat_count", "command_interval_s", "mode_settle_s",
    }, "transport")
    if not isinstance(transport["port"], str) or not transport["port"].strip():
        raise ConfigurationError("transport.port must be a nonempty COM/TTY device name")
    if transport["serial_baudrate"] != 921600:
        raise ConfigurationError("U2CAN serial_baudrate must be 921600")
    if transport["serial_data_bits"] != 8 or transport["serial_parity"] != "N" or transport["serial_stop_bits"] != 1:
        raise ConfigurationError("U2CAN serial framing must be 8N1")
    if transport["can_bitrate"] != 1000000:
        raise ConfigurationError("this configuration expects the U2CAN and motors to be set to classic CAN 1 Mbps")
    _number(transport["read_timeout_s"], "transport.read_timeout_s", minimum=0, maximum=1, strict_min=True)
    _number(transport["loop_hz"], "transport.loop_hz", minimum=0, maximum=300, strict_min=True)
    _number(transport["feedback_timeout_s"], "transport.feedback_timeout_s", minimum=0, maximum=10, strict_min=True)
    _number(transport["pos_vel_feedback_timeout_s"], "transport.pos_vel_feedback_timeout_s", minimum=0, maximum=10, strict_min=True)
    _number(transport["status_refresh_interval_s"], "transport.status_refresh_interval_s", minimum=0, maximum=5, strict_min=True)
    feedback_timeout_limits = (
        float(transport["feedback_timeout_s"]),
        float(transport["pos_vel_feedback_timeout_s"]),
    )
    if any(float(transport["status_refresh_interval_s"]) >= limit for limit in feedback_timeout_limits):
        raise ConfigurationError("transport.status_refresh_interval_s must be less than both feedback timeouts")
    if 7.0 * float(transport["status_refresh_interval_s"]) >= min(feedback_timeout_limits):
        raise ConfigurationError(
            "seven status_refresh_interval_s periods must fit inside both feedback timeouts"
        )
    _number(transport["tx_watchdog_timeout_s"], "transport.tx_watchdog_timeout_s", minimum=0, maximum=10, strict_min=True)
    if float(transport["tx_watchdog_timeout_s"]) < 3.0 / float(transport["loop_hz"]):
        raise ConfigurationError("transport.tx_watchdog_timeout_s must cover at least three MIT loop periods")
    if float(transport["tx_watchdog_timeout_s"]) >= float(transport["feedback_timeout_s"]):
        raise ConfigurationError("transport.tx_watchdog_timeout_s must be less than feedback_timeout_s")
    if not isinstance(transport["command_repeat_count"], int) or isinstance(transport["command_repeat_count"], bool) or not 1 <= transport["command_repeat_count"] <= 10:
        raise ConfigurationError("transport.command_repeat_count must be an integer in [1, 10]")
    _number(transport["command_interval_s"], "transport.command_interval_s", minimum=0, maximum=0.1)
    _number(transport["mode_settle_s"], "transport.mode_settle_s", minimum=0, maximum=1)
    motors = _mapping(cfg["motors"], "motors")
    if tuple(motors.keys()) != JOINT_NAMES:
        raise ConfigurationError("motors must contain joint1..joint7 in joint order")
    seen_ids = set()
    for joint_name in JOINT_NAMES:
        motor = _mapping(motors[joint_name], f"motors.{joint_name}")
        _require_keys(motor, {"can_id", "master_id", "channel", "model", "sdk_motor_type", "direction", "zero_offset_rad", "gear_ratio", "limits", "gains", "protocol"}, f"motors.{joint_name}")
        for key in ("can_id", "master_id", "channel"):
            value = motor[key]
            if not isinstance(value, int) or isinstance(value, bool) or value < 0:
                raise ConfigurationError(f"motors.{joint_name}.{key} must be a nonnegative integer")
        if motor["channel"] != 0:
            raise ConfigurationError("U2CAN serial transport has one CAN bus; motors.channel must be 0")
        if motor["can_id"] == 0 or motor["master_id"] == 0 or motor["can_id"] > 0x7FF or motor["master_id"] > 0x7FF:
            raise ConfigurationError(f"motors.{joint_name} CAN IDs must be in [1, 2047]")
        for key in ("can_id", "master_id"):
            identity = motor[key]
            if identity in seen_ids:
                raise ConfigurationError(f"duplicate CAN/master ID: {identity}")
            seen_ids.add(identity)
        if not isinstance(motor["model"], str) or not motor["model"].strip():
            raise ConfigurationError(f"motors.{joint_name}.model must be a nonempty label")
        if not isinstance(motor["sdk_motor_type"], str) or motor["sdk_motor_type"] not in MOTOR_TYPES:
            raise ConfigurationError(f"motors.{joint_name}.sdk_motor_type is not supported by the Damiao MIT protocol")
        expected_models = MOTOR_MODEL_TYPES.get(motor["sdk_motor_type"])
        if expected_models is not None and motor["model"] not in expected_models:
            raise ConfigurationError(
                f"motors.{joint_name}.model {motor['model']!r} does not match "
                f"sdk_motor_type {motor['sdk_motor_type']!r}"
            )
        direction = _number(motor["direction"], f"motors.{joint_name}.direction")
        if direction not in (-1.0, 1.0):
            raise ConfigurationError(f"motors.{joint_name}.direction must be -1 or 1")
        _number(motor["zero_offset_rad"], f"motors.{joint_name}.zero_offset_rad")
        gear_ratio = _number(motor["gear_ratio"], f"motors.{joint_name}.gear_ratio", minimum=0, strict_min=True)
        limits = _mapping(motor["limits"], f"motors.{joint_name}.limits")
        _require_keys(limits, {
            "q_min", "q_max", "velocity", "acceleration", "jerk",
            "following_error", "pos_vel_following_error", "rated_torque_nm",
            "peak_torque_nm",
        }, f"motors.{joint_name}.limits")
        q_min = _number(limits["q_min"], f"motors.{joint_name}.limits.q_min")
        q_max = _number(limits["q_max"], f"motors.{joint_name}.limits.q_max")
        if q_min >= q_max:
            raise ConfigurationError(f"motors.{joint_name} q_min must be less than q_max")
        for key in (
            "velocity", "acceleration", "jerk", "following_error",
            "pos_vel_following_error", "rated_torque_nm", "peak_torque_nm",
        ):
            _number(limits[key], f"motors.{joint_name}.limits.{key}", minimum=0, strict_min=True)
        if float(limits["rated_torque_nm"]) > float(limits["peak_torque_nm"]):
            raise ConfigurationError(
                f"motors.{joint_name}.limits.rated_torque_nm cannot exceed peak_torque_nm"
            )
        protocol = _mapping(motor["protocol"], f"motors.{joint_name}.protocol")
        _require_keys(protocol, {"q_max", "dq_max", "tau_max", "kp_max", "kd_max"}, f"motors.{joint_name}.protocol")
        for key in protocol:
            _number(protocol[key], f"motors.{joint_name}.protocol.{key}", minimum=0, strict_min=True)
        max_q, max_dq, max_tau = MOTOR_PROTOCOL_CAPS[motor["sdk_motor_type"]]
        if not math.isclose(float(protocol["tau_max"]), max_tau, rel_tol=0.0, abs_tol=1e-6):
            raise ConfigurationError(
                f"motors.{joint_name}.protocol.tau_max must match the Damiao SDK range "
                f"{max_tau:g} Nm for {motor['sdk_motor_type']}"
            )
        if protocol["q_max"] > max_q or protocol["dq_max"] > max_dq or protocol["tau_max"] > max_tau:
            raise ConfigurationError(f"motors.{joint_name}.protocol exceeds the configured SDK motor type range")
        if protocol["kp_max"] > 500.0 or protocol["kd_max"] > 5.0:
            raise ConfigurationError(f"motors.{joint_name}.protocol Kp/Kd exceed MIT encoding range")
        firmware_torque_limit = float(protocol["tau_max"]) * gear_ratio
        torque_ratings = MOTOR_JOINT_TORQUE_RATINGS.get(motor["sdk_motor_type"])
        if torque_ratings is not None:
            rated_nameplate, peak_nameplate = torque_ratings
            if not math.isclose(
                float(limits["rated_torque_nm"]), rated_nameplate, rel_tol=0.0, abs_tol=1e-6,
            ):
                raise ConfigurationError(
                    f"motors.{joint_name}.limits.rated_torque_nm must match the configured "
                    f"{motor['sdk_motor_type']} rating of {rated_nameplate:g} Nm"
                )
            if not math.isclose(
                float(limits["peak_torque_nm"]), peak_nameplate, rel_tol=0.0, abs_tol=1e-6,
            ):
                raise ConfigurationError(
                    f"motors.{joint_name}.limits.peak_torque_nm must match the configured "
                    f"{motor['sdk_motor_type']} peak of {peak_nameplate:g} Nm"
                )
        if float(limits["rated_torque_nm"]) > firmware_torque_limit:
            raise ConfigurationError(
                f"motors.{joint_name} rated torque exceeds the joint-side firmware MIT torque range"
            )
        if max(abs(direction * gear_ratio * q_min + float(motor["zero_offset_rad"])), abs(direction * gear_ratio * q_max + float(motor["zero_offset_rad"]))) > protocol["q_max"]:
            raise ConfigurationError(f"motors.{joint_name} joint limits exceed protocol position range")
        if float(limits["velocity"]) * gear_ratio > protocol["dq_max"]:
            raise ConfigurationError(f"motors.{joint_name} velocity limit exceeds motor-side protocol range")
        gains = _mapping(motor["gains"], f"motors.{joint_name}.gains")
        _require_keys(gains, {"kp", "kd", "tau_ff"}, f"motors.{joint_name}.gains")
        _number(gains["kp"], f"motors.{joint_name}.gains.kp", minimum=0, maximum=protocol["kp_max"])
        _number(gains["kd"], f"motors.{joint_name}.gains.kd", minimum=0, maximum=protocol["kd_max"])
        _number(gains["tau_ff"], f"motors.{joint_name}.gains.tau_ff", minimum=-protocol["tau_max"], maximum=protocol["tau_max"])
        if abs(float(gains["tau_ff"])) / float(motor["gear_ratio"]) > protocol["tau_max"]:
            raise ConfigurationError(f"motors.{joint_name}.gains.tau_ff exceeds motor-side torque range after gear mapping")

    kinematics = _mapping(cfg["kinematics"], "kinematics")
    _require_keys(kinematics, {
        "urdf", "base_link", "tool_link", "tool_offset", "joint_names", "self_collision", "ik",
    }, "kinematics")
    for key in ("urdf", "base_link", "tool_link"):
        if not isinstance(kinematics[key], str) or not kinematics[key]:
            raise ConfigurationError(f"kinematics.{key} must be a nonempty string")
    if kinematics["joint_names"] != list(JOINT_NAMES):
        raise ConfigurationError("kinematics.joint_names must match motors joint1..joint7 order")
    self_collision = _mapping(kinematics["self_collision"], "kinematics.self_collision")
    _require_keys(self_collision, {
        "enabled", "sample_step_rad", "mesh_box_segment_length_m", "margin_m",
    }, "kinematics.self_collision")
    if not isinstance(self_collision["enabled"], bool):
        raise ConfigurationError("kinematics.self_collision.enabled must be boolean")
    _number(
        self_collision["sample_step_rad"], "kinematics.self_collision.sample_step_rad",
        minimum=0, maximum=0.02, strict_min=True,
    )
    _number(
        self_collision["mesh_box_segment_length_m"], "kinematics.self_collision.mesh_box_segment_length_m",
        minimum=0, maximum=0.08, strict_min=True,
    )
    _number(
        self_collision["margin_m"], "kinematics.self_collision.margin_m",
        minimum=0, maximum=0.02,
    )
    tool_offset = _mapping(kinematics["tool_offset"], "kinematics.tool_offset")
    _require_keys(tool_offset, {"xyz", "rpy"}, "kinematics.tool_offset")
    for key in ("xyz", "rpy"):
        values = tool_offset[key]
        if not isinstance(values, list) or len(values) != 3:
            raise ConfigurationError(f"kinematics.tool_offset.{key} must contain three numbers")
        for i, value in enumerate(values):
            _number(value, f"kinematics.tool_offset.{key}[{i}]")
    ik = _mapping(kinematics["ik"], "kinematics.ik")
    _require_keys(ik, {
        "finite_difference_rad", "damping", "max_step_rad", "position_weight", "rotation_weight",
        "position_tolerance_m", "rotation_tolerance_rad", "max_iterations",
        "nullspace_step_rad", "manipulability_gradient_step_rad",
        "singularity_characteristic_length_m", "singularity_warning_ratio",
        "singularity_minimum_ratio", "singularity_max_damping_scale", "singularity_escape_progress_tolerance",
    }, "kinematics.ik")
    for key in (
        "finite_difference_rad", "damping", "max_step_rad", "position_weight", "rotation_weight",
        "position_tolerance_m", "rotation_tolerance_rad",
        "manipulability_gradient_step_rad",
        "singularity_characteristic_length_m", "singularity_warning_ratio", "singularity_minimum_ratio",
        "singularity_max_damping_scale",
    ):
        _number(ik[key], f"kinematics.ik.{key}", minimum=0, strict_min=True)
    _number(ik["nullspace_step_rad"], "kinematics.ik.nullspace_step_rad", minimum=0, maximum=0.1)
    if float(ik["manipulability_gradient_step_rad"]) > 0.1:
        raise ConfigurationError("kinematics.ik.manipulability_gradient_step_rad must be <= 0.1")
    _number(ik["singularity_escape_progress_tolerance"], "kinematics.ik.singularity_escape_progress_tolerance", minimum=0)
    if float(ik["singularity_minimum_ratio"]) >= float(ik["singularity_warning_ratio"]):
        raise ConfigurationError("kinematics.ik.singularity_minimum_ratio must be below singularity_warning_ratio")
    if float(ik["singularity_warning_ratio"]) > 1.0:
        raise ConfigurationError("kinematics.ik.singularity_warning_ratio must be <= 1")
    if float(ik["singularity_minimum_ratio"]) > 1.0:
        raise ConfigurationError("kinematics.ik.singularity_minimum_ratio must be <= 1")
    if float(ik["singularity_max_damping_scale"]) < 1.0:
        raise ConfigurationError("kinematics.ik.singularity_max_damping_scale must be >= 1")
    if not isinstance(ik["max_iterations"], int) or isinstance(ik["max_iterations"], bool) or ik["max_iterations"] < 0:
        raise ConfigurationError("kinematics.ik.max_iterations must be a nonnegative integer")

    dynamics = _mapping(cfg["dynamics"], "dynamics")
    _require_keys(dynamics, {
        "update_hz", "watchdog_timeout_s", "gravity_scale", "zero_gravity_damping_nm_s_per_rad",
        "inertia_scale", "coriolis_enabled", "coriolis_scale",
        "rotor_inertia_joint_kg_m2", "payload_mass_kg", "payload_com_tool_m", "torque_slew_nm_s", "friction",
    }, "dynamics")
    _number(dynamics["update_hz"], "dynamics.update_hz", minimum=0, maximum=1000, strict_min=True)
    if float(dynamics["update_hz"]) > float(transport["loop_hz"]):
        raise ConfigurationError("dynamics.update_hz cannot exceed transport.loop_hz")
    _number(dynamics["watchdog_timeout_s"], "dynamics.watchdog_timeout_s", minimum=0, maximum=10, strict_min=True)
    if float(dynamics["watchdog_timeout_s"]) < 3.0 / float(dynamics["update_hz"]):
        raise ConfigurationError("dynamics.watchdog_timeout_s must cover at least three feedforward update periods")
    for key in ("payload_com_tool_m",):
        values = dynamics[key]
        if not isinstance(values, list) or len(values) != 3:
            raise ConfigurationError(f"dynamics.{key} must contain three numbers")
        for i, value in enumerate(values):
            _number(value, f"dynamics.{key}[{i}]")
    for key in (
        "gravity_scale", "zero_gravity_damping_nm_s_per_rad", "inertia_scale", "coriolis_scale",
        "rotor_inertia_joint_kg_m2", "torque_slew_nm_s",
    ):
        values = dynamics[key]
        if not isinstance(values, list) or len(values) != 7:
            raise ConfigurationError(f"dynamics.{key} must contain seven values")
        for i, value in enumerate(values):
            _number(value, f"dynamics.{key}[{i}]", minimum=0,
                    strict_min=(key == "torque_slew_nm_s"))
    _number(dynamics["payload_mass_kg"], "dynamics.payload_mass_kg", minimum=0)
    if not isinstance(dynamics["coriolis_enabled"], bool):
        raise ConfigurationError("dynamics.coriolis_enabled must be boolean")
    friction = _mapping(dynamics["friction"], "dynamics.friction")
    _require_keys(friction, {"enabled", "torque_nm", "position_error_deadband_rad", "velocity_smoothing_rad_s"}, "dynamics.friction")
    if not isinstance(friction["enabled"], bool):
        raise ConfigurationError("dynamics.friction.enabled must be boolean")
    magnitudes = friction["torque_nm"]
    if not isinstance(magnitudes, list) or len(magnitudes) != 7:
        raise ConfigurationError("dynamics.friction.torque_nm must contain seven values")
    for i, value in enumerate(magnitudes):
        _number(value, f"dynamics.friction.torque_nm[{i}]", minimum=0)
    _number(
        friction["position_error_deadband_rad"],
        "dynamics.friction.position_error_deadband_rad",
        minimum=0,
        strict_min=True,
    )
    _number(
        friction["velocity_smoothing_rad_s"],
        "dynamics.friction.velocity_smoothing_rad_s",
        minimum=0,
        strict_min=True,
    )

    motion = _mapping(cfg["motion"], "motion")
    _require_keys(motion, {
        "cartesian_velocity_m_s", "cartesian_acceleration_m_s2",
        "cartesian_position_step_m", "cartesian_rotation_step_rad", "minimum_duration_s",
        "movep_blend_radius_m", "maximum_joint_step_rad", "moves_tangent_scale",
        "cartesian_ik_max_refinements", "singularity_escape_enabled",
        "singularity_escape_max_joint_delta_rad", "singularity_escape_max_iterations",
        "singularity_check_step_rad",
        "settle_position_tolerance_rad", "pos_vel_settle_position_tolerance_rad",
        "pos_vel_tracking_min_speed_rad_s", "pos_vel_tracking_error_gain_per_s",
        "pos_vel_trajectory_speed_scale", "pos_vel_settle_stable_duration_s",
        "settle_velocity_tolerance_rad_s", "settle_timeout_s",
        "settle_stall_timeout_s", "settle_min_progress_rad", "settle_stable_cycles",
        "enable_hold_duration_s", "park_velocity_rad_s",
    }, "motion")
    for key in (
        "cartesian_velocity_m_s", "cartesian_acceleration_m_s2",
        "cartesian_position_step_m", "cartesian_rotation_step_rad", "minimum_duration_s", "maximum_joint_step_rad",
        "singularity_escape_max_joint_delta_rad",
        "singularity_check_step_rad", "settle_position_tolerance_rad",
        "pos_vel_settle_position_tolerance_rad", "pos_vel_settle_stable_duration_s",
        "settle_velocity_tolerance_rad_s", "settle_timeout_s",
        "settle_stall_timeout_s", "settle_min_progress_rad", "enable_hold_duration_s",
    ):
        _number(motion[key], f"motion.{key}", minimum=0, strict_min=True)
    if not isinstance(motion["singularity_escape_enabled"], bool):
        raise ConfigurationError("motion.singularity_escape_enabled must be boolean")
    for key in ("cartesian_ik_max_refinements", "singularity_escape_max_iterations"):
        if not isinstance(motion[key], int) or isinstance(motion[key], bool) or motion[key] < 0:
            raise ConfigurationError(f"motion.{key} must be a nonnegative integer")
    if motion["cartesian_ik_max_refinements"] > 8:
        raise ConfigurationError("motion.cartesian_ik_max_refinements must be <= 8")
    if not 1 <= motion["singularity_escape_max_iterations"] <= 32:
        raise ConfigurationError("motion.singularity_escape_max_iterations must be between 1 and 32")
    _number(
        motion["pos_vel_trajectory_speed_scale"],
        "motion.pos_vel_trajectory_speed_scale",
        minimum=0,
        maximum=1,
        strict_min=True,
    )
    _number(
        motion["pos_vel_tracking_error_gain_per_s"],
        "motion.pos_vel_tracking_error_gain_per_s",
        minimum=0,
    )
    if float(motion["pos_vel_settle_position_tolerance_rad"]) > float(motion["settle_position_tolerance_rad"]):
        raise ConfigurationError(
            "motion.pos_vel_settle_position_tolerance_rad must not exceed motion.settle_position_tolerance_rad"
        )
    park_velocity = motion["park_velocity_rad_s"]
    if not isinstance(park_velocity, list) or len(park_velocity) != 7:
        raise ConfigurationError("motion.park_velocity_rad_s must contain seven positive values")
    for i, value in enumerate(park_velocity):
        speed = _number(value, f"motion.park_velocity_rad_s[{i}]", minimum=0, strict_min=True)
        motor = cfg["motors"][JOINT_NAMES[i]]
        if speed > float(motor["limits"]["velocity"]):
            raise ConfigurationError(f"motion.park_velocity_rad_s[{i}] exceeds the configured joint velocity limit")
        if speed * float(motor["gear_ratio"]) > float(motor["protocol"]["dq_max"]):
            raise ConfigurationError(f"motion.park_velocity_rad_s[{i}] exceeds the motor-side protocol limit")
    tracking_floor = motion["pos_vel_tracking_min_speed_rad_s"]
    if not isinstance(tracking_floor, list) or len(tracking_floor) != 7:
        raise ConfigurationError("motion.pos_vel_tracking_min_speed_rad_s must contain seven positive values")
    for i, value in enumerate(tracking_floor):
        speed = _number(value, f"motion.pos_vel_tracking_min_speed_rad_s[{i}]", minimum=0, strict_min=True)
        motor = cfg["motors"][JOINT_NAMES[i]]
        if speed > float(motor["limits"]["velocity"]):
            raise ConfigurationError(
                f"motion.pos_vel_tracking_min_speed_rad_s[{i}] exceeds the configured joint velocity limit"
            )
        if speed * float(motor["gear_ratio"]) > float(motor["protocol"]["dq_max"]):
            raise ConfigurationError(
                f"motion.pos_vel_tracking_min_speed_rad_s[{i}] exceeds the motor-side protocol limit"
            )
    _number(motion["movep_blend_radius_m"], "motion.movep_blend_radius_m", minimum=0)
    _number(motion["moves_tangent_scale"], "motion.moves_tangent_scale", minimum=0, maximum=1, strict_min=True)
    if not isinstance(motion["settle_stable_cycles"], int) or isinstance(motion["settle_stable_cycles"], bool) or motion["settle_stable_cycles"] < 1:
        raise ConfigurationError("motion.settle_stable_cycles must be a positive integer")
    if float(motion["settle_stall_timeout_s"]) > float(motion["settle_timeout_s"]):
        raise ConfigurationError("motion.settle_stall_timeout_s cannot exceed settle_timeout_s")
    if float(motion["pos_vel_settle_stable_duration_s"]) > float(motion["settle_timeout_s"]):
        raise ConfigurationError("motion.pos_vel_settle_stable_duration_s cannot exceed settle_timeout_s")
    safety = _mapping(cfg["safety"], "safety")
    _require_keys(safety, {
        "enable_feedback_wait_s", "fault_on_motor_error", "hold_on_fault", "torque_ff_enabled",
        "feedback_timeout_consecutive_cycles", "motor_temperature_warning_c",
        "motor_temperature_critical_c", "log_level",
    }, "safety")
    _number(safety["enable_feedback_wait_s"], "safety.enable_feedback_wait_s", minimum=0, strict_min=True)
    if (
        not isinstance(safety["feedback_timeout_consecutive_cycles"], int)
        or isinstance(safety["feedback_timeout_consecutive_cycles"], bool)
        or safety["feedback_timeout_consecutive_cycles"] < 1
    ):
        raise ConfigurationError("safety.feedback_timeout_consecutive_cycles must be a positive integer")
    _number(safety["motor_temperature_warning_c"], "safety.motor_temperature_warning_c", minimum=0, maximum=250, strict_min=True)
    _number(safety["motor_temperature_critical_c"], "safety.motor_temperature_critical_c", minimum=0, maximum=250, strict_min=True)
    if float(safety["motor_temperature_warning_c"]) >= float(safety["motor_temperature_critical_c"]):
        raise ConfigurationError("motor temperature warning threshold must be below critical threshold")
    for key in ("fault_on_motor_error", "hold_on_fault", "torque_ff_enabled"):
        if not isinstance(safety[key], bool):
            raise ConfigurationError(f"safety.{key} must be boolean")
    if not safety["fault_on_motor_error"] or not safety["hold_on_fault"]:
        raise ConfigurationError("motor faults must remain enabled and held; both safety flags must be true")
    if not isinstance(safety["log_level"], str) or safety["log_level"] not in {"DEBUG", "INFO", "WARNING", "ERROR"}:
        raise ConfigurationError("safety.log_level must be DEBUG, INFO, WARNING or ERROR")
    return cfg


def _merge_known(target: Dict[str, Any], update: Mapping[str, Any], path: str = "config"):
    _mapping(update, path)
    for key, value in update.items():
        if key not in target:
            raise ConfigurationError(f"{path}.{key} is not a configurable key")
        if isinstance(target[key], dict):
            _merge_known(target[key], _mapping(value, f"{path}.{key}"), f"{path}.{key}")
        else:
            target[key] = copy.deepcopy(value)


class ConfigStore:
    def __init__(self, path: Path = DEFAULT_CONFIG_PATH):
        self.path = Path(path).resolve()
        self._lock = RLock()
        self._config = self._load()

    def _load(self) -> Dict[str, Any]:
        try:
            with self.path.open("r", encoding="utf-8") as stream:
                data = yaml.safe_load(stream)
        except OSError as exc:
            raise ConfigurationError(f"cannot read config {self.path}: {exc}") from exc
        except yaml.YAMLError as exc:
            raise ConfigurationError(f"invalid YAML in {self.path}: {exc}") from exc
        return validate_config(data)

    def get(self) -> Dict[str, Any]:
        with self._lock:
            return copy.deepcopy(self._config)

    def reload(self) -> Dict[str, Any]:
        with self._lock:
            self._config = self._load()
            return copy.deepcopy(self._config)

    def read_candidate(self) -> Dict[str, Any]:
        with self._lock:
            return self._load()

    def preview(self, changes: Mapping[str, Any]) -> Dict[str, Any]:
        with self._lock:
            candidate = copy.deepcopy(self._config)
            _merge_known(candidate, changes)
            return validate_config(candidate)

    def adopt(self, candidate: Mapping[str, Any]) -> Dict[str, Any]:
        with self._lock:
            self._config = validate_config(candidate)
            return copy.deepcopy(self._config)

    def update(self, changes: Mapping[str, Any]) -> Dict[str, Any]:
        with self._lock:
            candidate = copy.deepcopy(self._config)
            _merge_known(candidate, changes)
            candidate = validate_config(candidate)
            self._write_atomic(candidate)
            self._config = candidate
            return copy.deepcopy(candidate)

    def replace(self, config: Mapping[str, Any]) -> Dict[str, Any]:
        with self._lock:
            candidate = validate_config(config)
            self._write_atomic(candidate)
            self._config = candidate
            return copy.deepcopy(candidate)

    def _write_atomic(self, config: Dict[str, Any]):
        self.path.parent.mkdir(parents=True, exist_ok=True)
        fd, temp_name = tempfile.mkstemp(prefix=f".{self.path.name}.", suffix=".tmp", dir=self.path.parent)
        try:
            with os.fdopen(fd, "w", encoding="utf-8", newline="\n") as stream:
                yaml.safe_dump(config, stream, allow_unicode=True, sort_keys=False, default_flow_style=False)
                stream.flush()
                os.fsync(stream.fileno())
            os.replace(temp_name, self.path)
        except Exception:
            try:
                os.unlink(temp_name)
            except OSError:
                pass
            raise

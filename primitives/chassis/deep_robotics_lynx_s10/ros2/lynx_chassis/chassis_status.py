"""Read-only S10 usage-mode check and motion eligibility (no posture commands)."""

import math
import os

from .monitor_protocol import basic_status


def velocity_limits():
    return (float(os.environ.get("LYNX_LINEAR_CEILING", ".4")),
            float(os.environ.get("LYNX_ANGULAR_CEILING", ".4")))


def usage_mode(host, port=30004, timeout=1.5):
    mode = basic_status(host, port, timeout).get("ControlUsageMode")
    return mode if mode in (0, 1, 2) else None


def chassis_blockers(state, gait, motion_age, mode, mode_age):
    blockers = []
    if not math.isfinite(motion_age) or not 0 <= motion_age < 1.0:
        blockers.append("motion_feedback_stale")
    if state != 17:
        blockers.append("not_rl_control")
    if gait not in (0x3002, 0x3003):
        blockers.append("not_navigation_gait")
    if mode != 1 or not math.isfinite(mode_age) or not 0 <= mode_age < 3.0:
        blockers.append("navigation_usage_mode_unverified")
    return blockers


def gait_relay_allowed(
    target, state, motion_age, mode, mode_age, status_age, publishers
):
    """A known navigation gait is permitted only with live RL/navigation feedback."""
    return (
        target in (0x3002, 0x3003)
        and state == 17
        and mode == 1
        and all(
            type(age) in (float, int) and math.isfinite(age) and 0 <= age < limit
            for age, limit in ((motion_age, 1.0), (mode_age, 3.0), (status_age, 1.0))
        )
        and publishers == 1
    )


NAV_GAITS = {'flat': 0x3002, 'stairs': 0x3003}
MEASURED_GAITS = {0x1001: 'flat', 0x1003: 'stairs', **{v: k for k, v in NAV_GAITS.items()}}
MODES = {'regular': 0, 'navigation': 1}


def semantic_status(state, gait, motion_age, mode, mode_age, motion_enabled, gait_enabled, manual):
    blockers = chassis_blockers(state, gait, motion_age, mode, mode_age)
    if not motion_enabled:
        blockers.append('motion_disabled')
    motion_fresh = 0 <= motion_age < 1.
    mode_fresh = 0 <= mode_age < 3.
    manual_enabled = manual and motion_enabled
    return {
        'ready': not blockers,
        'ready_for_gait_change': (motion_enabled and gait_enabled and motion_fresh and mode_fresh
                                  and state == 17 and mode == MODES['navigation']),
        'gait': MEASURED_GAITS.get(gait, 'unknown') if motion_fresh else 'unknown',
        'control_mode': next((k for k, v in MODES.items() if mode_fresh and v == mode), 'unknown'),
        'posture': {17:'stand', 4:'crouch'}.get(state, 'unknown') if motion_fresh else 'unknown',
        'supported_gaits': list(NAV_GAITS),
        'manual_controls': {
            'mode': list(MODES) if manual_enabled else [],
            'gait': list(NAV_GAITS) if manual_enabled and gait_enabled else [],
            'posture': ['stand', 'crouch'] if manual_enabled else [],
        },
        'motion_output_enabled': motion_enabled,
        'gait_output_enabled': motion_enabled and gait_enabled,
        'motion_feedback_age_s': motion_age if math.isfinite(motion_age) else None,
        'mode_feedback_age_s': mode_age if math.isfinite(mode_age) else None,
        'blocked_reasons': blockers,
        'diagnostics': {'raw_state': state, 'raw_gait': gait, 'raw_mode': mode},
    }


def fault_snapshot(msg):
    levels = ('debug', 'info', 'notice', 'warning', 'error', 'critical', 'alert', 'emergency')
    faults = []
    for event in msg.active_faults:
        severity = max(event.severities, default=-1)
        faults.append({
            'category': 'joint_position_limit' if event.code == 0x8014 else 'vendor_fault',
            'severity': levels[severity] if 0 <= severity < len(levels) else 'unknown',
            'resources': list(event.resources), 'vendor_code': f'0x{event.code:04X}',
            'vendor_name': event.name,
        })
    return {'faults': faults, 'stamp_s': msg.timestamp.sec + msg.timestamp.nanosec / 1e9}

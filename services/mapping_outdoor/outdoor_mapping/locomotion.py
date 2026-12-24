# SPDX-License-Identifier: MulanPSL-2.0
"""Recording semantics; hardware feedback codes are deployment-owned data."""
import json
import math

CHASSIS_STATUS = 'robonix/primitive/chassis/status'
# Only pre-contract recordings use this fallback when metadata is absent.
LEGACY_GAIT_CODES = {0x1001: 'flat', 0x3002: 'flat', 0x1003: 'stairs', 0x3003: 'stairs'}


def code_number(value):
    if isinstance(value, str):
        try:
            value = int(value, 16 if value.lower().startswith('0x') else 10)
        except ValueError:
            raise ValueError('Gait code must be an integer or decimal/hex integer string') from None
    if type(value) is not int or not 0 <= value <= 0xffffffff:
        raise ValueError('Gait code must be a uint32 integer')
    return value


def profile(mode='legged', codes=None, *, semantic=False):
    if mode not in ('legged', 'wheeled'):
        raise ValueError('locomotion_mode must be legged or wheeled')
    if mode == 'wheeled':
        return dict(locomotion_mode=mode, gait_code_map={})
    if semantic:
        if codes is not None and codes != {}:
            raise ValueError('Semantic chassis status cannot use a gait code map')
        return dict(locomotion_mode=mode, gait_source='semantic', gait_code_map={})
    codes = LEGACY_GAIT_CODES if codes is None else codes
    if not isinstance(codes, dict) or not codes:
        raise ValueError('gait.code_map must be a nonempty mapping')
    normalized = {}
    for raw, label in codes.items():
        code = str(code_number(raw))
        if code in normalized or label not in ('flat', 'stairs', 'unknown'):
            raise ValueError('Duplicate gait code or invalid label; use flat/stairs/unknown')
        normalized[code] = label
    return dict(locomotion_mode=mode, gait_code_map=normalized)


def stored_profile(value):
    # Original maps predate wheel support and used the legacy legged code table.
    return profile(value.get('locomotion_mode', 'legged'), value.get('gait_code_map'),
                   semantic=value.get('gait_source') == 'semantic')


def require_compatible(a, b, operation):
    if stored_profile(a) != stored_profile(b):
        raise ValueError(f'Incompatible locomotion mode or gait code mapping for {operation}; '
                         'use a matching deployment or create a new map; automatic conversion is not supported')


def gait_label(codes, code):
    try:
        return codes.get(str(code_number(code)), 'unknown')
    except ValueError:
        return 'unknown'


def feedback_value(raw, field):
    for part in field.split('.'):
        raw = raw[part]
    return code_number(raw)


def chassis_feedback(data):
    body = json.loads(data)
    if not isinstance(body, dict):
        raise ValueError('Chassis status must be an object')
    gait = body.get('gait')
    age = body.get('motion_feedback_age_s')
    supported = body.get('supported_gaits')
    if (gait not in ('flat', 'stairs', 'unknown') or type(age) not in (float, int)
            or not math.isfinite(age) or age < 0 or not isinstance(supported, list)
            or not all(isinstance(label, str) for label in supported)):
        raise ValueError('Invalid chassis gait feedback')
    # Manual survey mode can report real gait with autonomous motion disarmed.
    return {'gait': gait, 'motion_feedback_age_s': age, 'supported_gaits': supported}


def road_gait(road, source):
    """Decode only the survey's own table, never the active body's table."""
    label, code = road.get('gait'), road.get('gait_code')
    if source['locomotion_mode'] != 'wheeled' and road.get('required_gait', label) != label:
        raise ValueError('Stored route requirement disagrees with the survey gait')
    if source['locomotion_mode'] == 'wheeled':
        if code is not None or label not in (None, 'unknown'):
            raise ValueError('Unexpected gait on a wheel survey')
        return 'wheeled' if road.get('required_gait') == 'wheeled' else 'unknown'
    if source.get('gait_source') == 'semantic':
        if code is not None or label not in ('flat', 'stairs', 'unknown'):
            raise ValueError('Invalid semantic survey gait')
        return label
    decoded = gait_label(source['gait_code_map'], code)
    if label is not None and label != decoded:
        raise ValueError('Stored road gait disagrees with the survey code map')
    return decoded

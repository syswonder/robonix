#!/usr/bin/env python3
"""Wrap the native rbnx boot command and report navigation status five seconds after startup, without controlling the chassis."""
import json
import os
from pathlib import Path
import signal
import subprocess
import time
from urllib.error import URLError
from urllib.request import ProxyHandler, build_opener

ROOT = Path(__file__).resolve().parent.parent
REASONS = {
    'lidar': 'No fresh LiDAR data received',
    'global_map': 'Global obstacle map not ready', 'local_map': 'Local obstacle map not ready',
    'localization': 'Localization not ready', 'heading': 'Robot heading not ready',
    'calibration': 'Mounting parameters not confirmed', 'motion_enabled': 'Navigation motion switch not enabled',
    'chassis': 'Chassis not ready; check motion permissions, gait, and feedback freshness',
    'sensor_extrinsics': 'Sensor mounting parameters not ready',
    'service_active': 'Navigation service not active yet', 'controller_stopped': 'Chassis stop not yet confirmed',
    'odometry': 'Velocity feedback from outdoor localization not ready', 'actions': 'Path planning or tracking service not ready',
    'exclusive_owners': 'Duplicate control services present', 'command_guard': 'Motion command guard service not ready',
    'planner_server': 'Path planning service not ready', 'controller_server': 'Path tracking service not ready',
    'tf': 'Map-to-robot coordinate transform not ready',
    'map_coordinate_reference_mismatch': 'Map not yet bound to outdoor localization',
    'scene_execution_disabled': 'Scene navigation execution not enabled',
    'waiting_for_stationary_imu_and_rtk': 'Waiting for a fixed RTK solution and 5 seconds of continuous standstill',
    'initializing': 'Localization initializing',
    'rtk_fix_required': 'Waiting for a fixed RTK solution',
}


def get_json(url):
    try:
        with build_opener(ProxyHandler({})).open(url, timeout=.4) as response:
            return json.load(response), None
    except (URLError, OSError, ValueError) as error:
        return {}, str(error)


def describe(scene, navigation, localization, errors):
    nav = scene.get('navigation') or navigation
    reasons = [REASONS.get(key, key) for key in nav.get('not_ready_reasons', [])]
    if not scene.get('is_active'):
        reasons.append((scene.get('binding') or {}).get('reason') or 'Scene outdoor map not yet fully loaded')
    if scene.get('map_hold_reason'):
        reasons.append(scene['map_hold_reason'])
    fusion = localization.get('fusion') or nav.get('fusion') or {}
    if not localization.get('ready', fusion.get('navigation_ready', False)):
        for key in ('fault', 'capture_block_reason'):
            if localization.get(key):
                reasons.append(REASONS.get(localization[key], localization[key]))
        diagnostic = localization.get('diagnostic') or {}
        if diagnostic.get('estimator_reason'):
            reason = diagnostic['estimator_reason']
            reasons.append(REASONS.get(reason, reason))
        if fusion.get('rtk_grade') != 'fixed':
            reasons.append('RTK has not reached a fixed solution (current: %s)' % fusion.get('rtk_grade', 'unknown'))
        if not fusion.get('estimate_valid'):
            reasons.append('Localization initialization: stationary capture %.1f/5 s' % (fusion.get('stationary_collected_s') or 0))
    reasons.extend(errors)
    ready = bool(scene.get('is_active') and scene.get('navigation', {}).get('ready'))
    return ready, list(dict.fromkeys(reasons))


def main():
    os.chdir(ROOT)
    port = int(os.environ['SCENE_WEB_PORT'])
    boot = subprocess.Popen(['rbnx', 'boot', '-f', 'robonix_manifest.yaml',
                             '--no-update-check', '-v'], start_new_session=True)
    stopping = False

    def stop(*_):
        nonlocal stopping
        stopping = True

    previous = {sig: signal.signal(sig, stop) for sig in (signal.SIGINT, signal.SIGTERM)}
    try:
        started = time.monotonic()
        report_at = started + 5
        last = None
        while boot.poll() is None and not stopping:
            if time.monotonic() >= report_at:
                scene, scene_error = get_json(f'http://127.0.0.1:{port}/api/outdoor/state')
                nav, nav_error = get_json('http://127.0.0.1:19985/api/status')
                loc, loc_error = get_json('http://127.0.0.1:19980/status')
                errors = [f'{name} not responding yet: {error}' for name, error in
                          (('Scene', scene_error), ('navigation service', nav_error), ('localization service', loc_error)) if error]
                ready, reasons = describe(scene, nav, loc, errors)
                message = ('Navigation ready, map: ' + str(scene.get('binding', {}).get('map_id')) if ready else
                           'Started %.0f s ago, navigation not available yet: %s' % (time.monotonic()-started, '; '.join(reasons) or 'waiting for services to be ready'))
                # Report only once; do not wait for localization or navigation to become ready, then keep native boot running.
                if not ready or last != message:
                    print(message, flush=True)
                last = message
                report_at = float("inf")
            time.sleep(.2)
        if not stopping:
            print('rbnx boot exited with code: %s' % boot.returncode, flush=True)
        return 0 if stopping else boot.returncode
    finally:
        if boot.poll() is None:
            os.killpg(boot.pid, signal.SIGINT)
            # Boot owns the teardown; give it the full shutdown budget before
            # any fallback. A second `rbnx shutdown` running at the same time
            # fights that teardown and leaves the state file unusable.
            try:
                boot.wait(timeout=60)
            except subprocess.TimeoutExpired:
                subprocess.run(['rbnx', 'shutdown', '-f', 'robonix_manifest.yaml'], timeout=60)
        for sig, handler in previous.items():
            signal.signal(sig, handler)


if __name__ == '__main__':
    raise SystemExit(main())

# SPDX-License-Identifier: MIT
# Copyright (c) 2026 OutdoorNav contributors
# License: ../../../capabilities/LICENSES/OutdoorNav-MIT.txt
"""Scene client for the outdoor navigation contracts, independent of the provider."""
import json
import logging
from logging.handlers import RotatingFileHandler
import os
from pathlib import Path
import re
import tempfile
import threading
import time

from robonix_api import ATLAS

NAV = 'robonix/service/navigation_outdoor/'
CONTROLS = {
    'mode': 'robonix/primitive/chassis/set_mode',
    'gait': 'robonix/primitive/chassis/set_gait',
    'posture': 'robonix/primitive/quadruped/posture',
}
MAX_REQUEST_RECORDS = 1024
MAX_REQUEST_BYTES = 2 * 1024 * 1024


def _available(provider_id, contract):
    return bool(provider_id and ATLAS.find_capability(
        contract_id=contract, provider_id=provider_id, transport='grpc'))


def _call(provider_id, contract, args, timeout=5):
    try:
        with ATLAS.connect_channel(consumer_id='scene', provider_id=provider_id,
                                   contract_id=contract, transport='grpc') as channel:
            return channel.call(args, timeout=timeout)
    except Exception as exc:
        raise ValueError(f'{contract} failed for {provider_id}: {exc}') from exc


def _object(encoded):
    data = json.loads(encoded)
    if not isinstance(data, dict):
        raise ValueError('Expected a JSON object from outdoor navigation')
    return data


class AtlasExecution:
    def __init__(self, provider_id):
        self.provider_id = provider_id

    def status(self, run_id=''):
        reply = _call(self.provider_id, NAV+'status', {'run_id': run_id})
        value = _object(reply.status_json)
        if reply.state == 'unavailable' or value.get('error'):
            raise ValueError(value.get('error') or 'Navigation unavailable')
        return value

    def follow_reference(self, payload):
        # An execution-owning channel cancels its unfinished run on close.
        # Scene instead polls and cancels by run_id across HTTP requests.
        import grpc
        import outdoor_execution_pb2 as messages
        import robonix_contracts_pb2_grpc as contracts
        try:
            with ATLAS.connect_capability(consumer_id='scene', provider_id=self.provider_id,
                                          contract_id=NAV+'follow_reference', transport='grpc') as ref:
                with grpc.insecure_channel(ref.endpoint, options=[('grpc.enable_http_proxy', 0)]) as channel:
                    stub = contracts.RobonixServiceNavigationOutdoorFollowReferenceStub(channel)
                    result = stub.FollowReference(messages.FollowReference_Request(
                        request_json=json.dumps(payload, allow_nan=False)), timeout=10)
        except grpc.RpcError as error:
            raise ValueError('Navigation submission was not confirmed') from error
        if not result.accepted or not result.run_id:
            raise ValueError(result.detail or 'Navigation did not accept the route')
        return result.run_id

    def cancel(self, run_id):
        result = _call(self.provider_id, NAV+'cancel', {'run_id':run_id})
        if not result.accepted:
            raise ValueError(result.detail)
        return self.status(run_id)


class SceneNavigation:
    def __init__(self, run_dir='rbnx-build/scene_requests', execution=None, policy=None,
                 execution_enabled=False, localization_config_path=None, navigation_http_url=None,
                 chassis_provider_id=None, provider_id='outdoor_execution',
                 localization_provider_id='localization_outdoor'):
        if navigation_http_url is not None:
            logging.getLogger(__name__).warning('navigation_http_url is ignored; snapshots use Atlas')
        self.provider_id = provider_id
        self.chassis_provider_id = chassis_provider_id
        self.localization_provider_id = localization_provider_id
        self.localization_config = Path(localization_config_path) if localization_config_path else None
        self.current_map = None
        self.map_reference_point = 'base_link'
        self.localization_log = None
        self.localization_logged_at = -float('inf')
        self.localization_logged_stage = None
        self.execution = execution or AtlasExecution(provider_id)
        self.execution_enabled = execution_enabled is True
        self.run_dir = Path(run_dir)
        self.lock = threading.RLock()
        self.policy = {'fixed_arrival_m':3., 'float_arrival_m':3., **(policy or {})}

    def control_chassis(self, payload):
        action, value = payload.get('action'), payload.get('value')
        if action in ('stand', 'crouch') and value is None:
            action, value = 'posture', action
        if not isinstance(action, str) or action not in CONTROLS or not isinstance(value, str):
            raise ValueError('Invalid chassis action')
        with self.lock:
            current = self.status()
            if (current.get('heading_calibration') or {}).get('active'):
                raise ValueError('Stop heading calibration before manual control')
            if (current.get('task') or {}).get('state') in ('accepted','planning','navigating','replanning','canceling'):
                raise ValueError('Stop navigation before manual control')
            allowed = current['chassis']['manual_controls'].get(action, [])
            if not self.execution_enabled or not self.chassis_provider_id or value not in allowed:
                raise ValueError('Manual action unavailable or not supported')
            args = {'posture_name':value} if action == 'posture' else {'value':value}
            reply = _call(self.chassis_provider_id, CONTROLS[action], args, 11)
            if action == 'posture':
                return {'ok':reply.success, 'detail':reply.message}
            return {'ok':reply.confirmed, 'detail':reply.detail}

    def calibrate_heading(self, payload):
        if not self.execution_enabled or not _available(self.provider_id, NAV+'calibrate_heading'):
            raise ValueError('Heading calibration unavailable')
        result = _call(self.provider_id, NAV+'calibrate_heading', {'request_json':json.dumps(payload)}, 5)
        if not result.ok:
            raise ValueError(result.detail)
        return _object(result.result_json)

    def costmap(self, layer):
        if layer not in ('global','local'):
            raise ValueError('Invalid costmap layer')
        return self._snapshot(layer)

    def clouds(self):
        return self._snapshot('cloud')

    def _snapshot(self, layer):
        result = _call(self.provider_id, NAV+'snapshot', {'layer':layer}, 2)
        if not result.ok:
            raise ValueError(result.detail)
        return _object(result.result_json)

    def bind_map(self, snapshot):
        with self.lock:
            if self.execution_enabled:
                current = self.execution.status()
                if (current.get('heading_calibration') or {}).get('active'):
                    raise ValueError('Stop heading calibration before loading a map')
                if (current.get('task') or {}).get('state') in ('accepted','planning','navigating','replanning','canceling'):
                    raise ValueError('Confirm navigation has stopped before binding another map')
            if self.localization_config:
                config = _object(self.localization_config.read_text())
                expected = dict(origin=snapshot['origin_wgs84'], map_id=snapshot['map_id'],
                                map_version=snapshot['version'], require_map_reference=True)
                unchanged = all(config.get(k) == v for k,v in expected.items())
                config.update(expected)
                for command in ((0,1) if unchanged else (2,0,1)):
                    reply = _call(self.localization_provider_id, 'robonix/lifecycle/driver',
                                  {'command':command, 'config_json':json.dumps(config) if command==0 else '{}'}, 25)
                    if not reply.ok:
                        raise ValueError('Localization map binding failed: '+reply.error)
            self.current_map = {k:snapshot[k] for k in ('map_id','version','origin_wgs84')}
            self.map_reference_point = snapshot.get('reference_point', 'base_link')

    def status(self):
        value = dict(self.execution.status())
        if value.get('error'):
            raise ValueError(value['error'])
        reference = value.get('coordinate_reference') or {}
        current = self.current_map
        antenna = (_object(self.localization_config.read_text()).get('antenna_xy_m', [0.,0.])
                   if self.localization_config else None)
        matches = (current is not None and reference.get('frame_id') == 'map'
                   and reference.get('axes') == 'east_north'
                   and all(reference.get(k)==v for k,v in current.items())
                   and reference.get('map_offset_xy_m') == [0.,0.]
                   and (antenna is None or reference.get('antenna_xy_m') == antenna)
                   and reference.get('reference_point') == self.map_reference_point)
        value['coordinate_reference_matches_map'] = matches
        state = dict(value.get('chassis') or {})
        controls = state.get('manual_controls') or {}
        state['manual_controls'] = {
            action: controls[action] for action, contract in CONTROLS.items()
            if self.execution_enabled and state.get('fresh') is True
            and isinstance(controls.get(action),list) and controls[action]
            and _available(self.chassis_provider_id, contract)
        }
        value['chassis'] = state
        value['heading_calibration_available'] = (self.execution_enabled and 'heading_calibration' in value
                                                  and _available(self.provider_id, NAV+'calibrate_heading'))
        for blocked, reason in ((not self.execution_enabled, 'scene_execution_disabled'),
                                (not matches, 'map_coordinate_reference_mismatch')):
            if blocked:
                value['ready'] = False
                value['not_ready_reasons'] = [*value.get('not_ready_reasons', []), reason]
        if isinstance(value.get('fusion'), dict):
            self.record_localization(value)
        return value

    def record_localization(self, value):
        fusion = value["fusion"]
        stage = (value.get("localization_grade"), fusion.get("rtk_grade"), fusion.get("stage"), fusion.get("recovery_id"))
        with self.lock:
            now = time.monotonic()
            if now-self.localization_logged_at < 1. and stage == self.localization_logged_stage:
                return
            if self.localization_log is None:
                self.run_dir.mkdir(parents=True, exist_ok=True)
                self.localization_log = RotatingFileHandler(self.run_dir/"localization.jsonl", maxBytes=2*1024*1024, backupCount=2, encoding="utf-8")
            fields = ("stage", "rtk_grade", "estimate_valid", "navigation_ready", "inertial", "inertial_elapsed_s",
                      "fusion_elapsed_s", "fusion_timer_reference", "outage_s", "recovery_id", "uncertainty")
            record = {"recorded_at_unix_s": time.time(), "map_id": (value.get("coordinate_reference") or {}).get("map_id"),
                      "grade": value.get("localization_grade"), **{k: fusion.get(k) for k in fields}}
            self.localization_log.emit(logging.LogRecord("outdoor.localization", logging.INFO, "", 0,
                                                        json.dumps(record, allow_nan=False), (), None))
            self.localization_logged_at, self.localization_logged_stage = now, stage

    def _follow_recorded(self, request_id, source, build):
        if not self.execution_enabled:
            raise ValueError("Scene execution is disabled in this deployment profile")
        if not isinstance(request_id, str) or not re.fullmatch("[a-f0-9]{32}", request_id):
            raise ValueError("request_id needs 32 lowercase hex characters")
        with self.lock:
            record_path = self.run_dir / (request_id + ".json")
            if record_path.exists():
                if record_path.stat().st_size > MAX_REQUEST_BYTES:
                    raise ValueError("Saved request exceeds the retention size limit")
                record = json.loads(record_path.read_text())
                if record["source_payload"] != source:
                    raise ValueError("request_id was used for a different goal or policy")
                request = record["execution_payload"]
            else:
                if sum(1 for _ in self.run_dir.glob("*.json")) >= MAX_REQUEST_RECORDS:
                    raise ValueError("Navigation request storage is full; archive completed records")
                request = build()
                encoded = json.dumps({"source_payload":source,"execution_payload":request}, allow_nan=False).encode()
                if len(encoded) > MAX_REQUEST_BYTES:
                    raise ValueError("Navigation request record exceeds 2 MiB")
                self.run_dir.mkdir(parents=True, exist_ok=True)
                with tempfile.NamedTemporaryFile(mode="wb", dir=self.run_dir, delete=False) as f:
                    f.write(encoded)
                    temporary = f.name
                os.replace(temporary, record_path)
            run_id = self.execution.follow_reference(request)
            return {"accepted":True,"run_id":run_id,**request}

    def reference_request(self, route, request_id):
        status = self.status()
        if not status["ready"]:
            raise ValueError("Navigation is not ready: " + str(status.get("not_ready_reasons", [])))
        if (route.get("frame_id") != "map"
                or route.get("origin_wgs84") != (self.current_map or {}).get("origin_wgs84")
                or (self.current_map and any(route.get(k) != self.current_map[k] for k in ("map_id", "version")))):
            raise ValueError("Route differs from the loaded map and localization reference")
        grade = status.get("localization_grade")
        if grade not in ("fixed", "float"):
            raise ValueError("No accepted localization grade")
        return {"frame_id": "map", "reference_path": route["reference_path"], "goal": route["goal"],
                "request_id": request_id, "localization_grade": grade,
                "arrival_tolerance_m": self.policy[grade + "_arrival_m"],
                "map_id": route["map_id"], "version": route["version"],
                "origin_wgs84": route["origin_wgs84"], "intervals": route.get("intervals", [])}

    def submit_reference(self, route, request_id, source):
        return self._follow_recorded(request_id, source, lambda: self.reference_request(route, request_id))

    def cancel(self, run_id):
        if not isinstance(run_id, str) or not re.fullmatch("[a-f0-9]{32}", run_id):
            raise ValueError("Invalid run_id")
        return self.execution.cancel(run_id)

"""Scene consumer of the independent navigation service; no device or velocity I/O."""

from contextlib import contextmanager
import json
import os
from pathlib import Path
import re
import tempfile
import threading
import time
from urllib.request import urlopen, Request
from urllib.error import HTTPError, URLError
from urllib.parse import urlsplit
from logging.handlers import RotatingFileHandler
import logging


from .http import ApiError

MAX_REQUEST_RECORDS = 1024
MAX_REQUEST_BYTES = 2 * 1024 * 1024


class AtlasExecution:
    def __init__(self, provider_id="outdoor_execution"):
        self.provider_id = provider_id

    @contextmanager
    def connection(self, action):
        from robonix_api import ATLAS
        from outdoor_nav.client import ExecutionClient

        contract = "robonix/service/navigation_outdoor/" + action
        found = ATLAS.find_unique_capability(
            contract_id=contract, provider_id=self.provider_id, transport="grpc"
        )
        channel = ATLAS.connect_capability(
            consumer_id="outdoor_scene", provider_id=found.provider_id,
            contract_id=contract, transport="grpc",
        )
        client = None
        try:
            client = ExecutionClient(channel.endpoint)
            yield client
        finally:
            if client is not None:
                client.close()
            channel.close()

    def status(self, run_id=""):
        with self.connection("status") as client:
            return client.status(run_id)

    def follow_reference(self, payload):
        with self.connection("follow_reference") as client:
            return client.follow_reference(payload)

    def cancel(self, run_id):
        with self.connection("cancel") as client:
            return client.cancel(run_id)


class AtlasChassis:
    def __init__(self, provider_id):
        self.provider_id = provider_id

    def control(self, action, value):
        import chassis_pb2
        import grpc
        import robonix_contracts_pb2_grpc as contracts
        from robonix_api import ATLAS

        method = {'mode': 'SetMode', 'gait': 'SetGait', 'posture': 'SetPosture'}[action]
        contract = ('robonix/primitive/quadruped/posture' if action == 'posture'
                    else 'robonix/primitive/chassis/set_' + action)
        found = ATLAS.find_unique_capability(contract_id=contract, provider_id=self.provider_id, transport='grpc')
        ref = ATLAS.connect_capability(consumer_id='outdoor_scene', provider_id=found.provider_id,
                                       contract_id=contract, transport='grpc')
        try:
            with grpc.insecure_channel(ref.endpoint, options=[('grpc.enable_http_proxy', 0)]) as channel:
                if action == 'posture':
                    import quadruped_pb2
                    stub = contracts.RobonixPrimitiveQuadrupedPostureStub(channel)
                    result = stub.SetPosture(quadruped_pb2.SetPosture_Request(posture_name=value), timeout=11)
                    return {'ok': result.success, 'detail': result.message}
                stub = getattr(contracts, 'RobonixPrimitiveChassis' + method + 'Stub')(channel)
                request = getattr(chassis_pb2, method + '_Request')(value=value)
                result = getattr(stub, method)(request, timeout=11)
                return {'ok': result.confirmed, 'detail': result.detail}
        except grpc.RpcError as error:
            raise ApiError(503, 'Chassis did not confirm the request') from error
        finally:
            ref.close()


class AtlasLocalization:
    def __init__(self, config_path, provider_id="localization_outdoor"):
        self.config_path, self.provider_id = Path(config_path), provider_id

    def bind(self, snapshot):
        from robonix_api import ATLAS
        import grpc
        import lifecycle_pb2
        import robonix_contracts_pb2_grpc as contracts
        config = json.loads(self.config_path.read_text())
        expected = {"origin": snapshot["origin_wgs84"], "map_id": snapshot["map_id"],
                    "map_version": snapshot["version"], "require_map_reference": True}
        unchanged = all(config.get(k) == v for k, v in expected.items())
        config.update(expected)
        contract = "robonix/lifecycle/driver"
        found = ATLAS.find_unique_capability(contract_id=contract, provider_id=self.provider_id, transport="grpc")
        ref = ATLAS.connect_capability(consumer_id="outdoor_scene", provider_id=found.provider_id,
                                      contract_id=contract, transport="grpc")
        try:
            with grpc.insecure_channel(ref.endpoint, options=[('grpc.enable_http_proxy', 0)]) as channel:
                driver = contracts.RobonixLifecycleDriverStub(channel)
                for command in ((0, 1) if unchanged else (2, 0, 1)):
                    response = driver.Driver(lifecycle_pb2.Driver_Request(
                        command=command, config_json=json.dumps(config) if command == 0 else '{}'), timeout=25)
                    if not response.ok:
                        raise ValueError("Localization map binding failed: "+str(response))
        finally:
            ref.close()


class SceneNavigation:
    def __init__(self, run_dir="rbnx-build/scene_requests", execution=None, policy=None,
                 execution_enabled=False, localization_config_path=None, navigation_http_url=None,
                 chassis_provider_id=None):
        if navigation_http_url is not None:
            address = urlsplit(navigation_http_url)
            if (address.scheme != 'http' or address.hostname not in ('127.0.0.1', 'localhost', '::1')
                    or address.username or address.password or address.query or address.fragment
                    or address.path not in ('', '/')):
                raise ValueError('navigation_http_url must be a local HTTP origin')
        self.navigation_http_url = navigation_http_url.rstrip('/') if navigation_http_url else None
        self.chassis = AtlasChassis(chassis_provider_id) if chassis_provider_id else None
        self.current_map = None
        self.map_reference_point = "base_link"
        self.localization_log = None
        self.localization_logged_at = -float("inf")
        self.localization_logged_stage = None
        self.localization = AtlasLocalization(localization_config_path) if localization_config_path else None
        self.execution = execution or AtlasExecution()
        self.execution_enabled = execution_enabled
        self.run_dir = Path(run_dir)
        self.lock = threading.RLock()
        self.policy = {"fixed_arrival_m": 3.0, "float_arrival_m": 3.0, **(policy or {})}

    def control_chassis(self, payload):
        if not self.execution_enabled or not self.chassis:
            raise ValueError('Manual chassis control is not enabled')
        action, value = payload.get('action'), payload.get('value')
        if action in ('stand', 'crouch') and value is None:
            action, value = 'posture', action
        if action not in ('mode', 'gait', 'posture') or not isinstance(value, str):
            raise ValueError('Invalid chassis action')
        with self.lock:
            current = self.execution.status()
            if current.get('heading_calibration', {}).get('active'):
                raise ValueError('Stop heading calibration before operating the chassis')
            task = current.get("task") or {}
            if task.get("state") in ("accepted", "planning", "navigating", "replanning", "canceling"):
                raise ValueError("Cancel navigation and wait for the task to finish before operating the chassis")
            state = current.get('chassis') or {}
            allowed = (state.get('manual_controls') or {}).get(action)
            if current.get('error') or state.get('fresh') is not True or not isinstance(allowed, list) or value not in allowed:
                raise ValueError('Chassis feedback stale or operation not supported')
            return self.chassis.control(action, value)

    def calibrate_heading(self, payload):
        if not self.execution_enabled or not self.navigation_http_url:
            raise ValueError('Heading calibration is not enabled in this deployment')
        request = Request(self.navigation_http_url+'/api/heading-calibration',
                          data=json.dumps(payload).encode(),
                          headers={'Content-Type':'application/json'}, method='POST')
        try:
            with urlopen(request, timeout=4) as response:
                return json.load(response)
        except HTTPError as error:
            raise ValueError(json.load(error).get('error', str(error))) from error

    def costmap(self, layer):
        if layer not in ('global', 'local'):
            raise ApiError(404, 'Unknown costmap layer')
        if not self.navigation_http_url:
            raise ApiError(503, 'Navigation costmap endpoint is not configured')
        try:
            with urlopen(self.navigation_http_url+'/api/costmaps/'+layer, timeout=2.) as response:
                return json.load(response)
        except HTTPError as error:
            try:
                detail = json.load(error).get('error', str(error))
            except (ValueError, AttributeError):
                detail = str(error)
            raise ApiError(503, detail) from error
        except (URLError, TimeoutError, OSError, ValueError) as error:
            raise ApiError(503, 'Navigation costmap unavailable: '+str(error)) from error

    def clouds(self):
        if not self.navigation_http_url:
            raise ApiError(503, 'Navigation cloud endpoint is not configured')
        try:
            with urlopen(self.navigation_http_url + '/api/clouds', timeout=2.) as response:
                return json.load(response)
        except HTTPError as error:
            try:
                detail = json.load(error).get('error', str(error))
            except (ValueError, AttributeError):
                detail = str(error)
            raise ApiError(503, detail) from error
        except (URLError, TimeoutError, OSError, ValueError) as error:
            raise ApiError(503, 'Navigation cloud unavailable: ' + str(error)) from error

    def bind_map(self, snapshot):
        with self.lock:
            if self.execution_enabled:
                current = self.execution.status()
                if current.get('heading_calibration', {}).get('active'):
                    raise ValueError('Stop heading calibration before switching maps')
                task = current.get("task") or {}
                if task.get("state") in ("accepted", "planning", "navigating", "replanning", "canceling"):
                    raise ValueError("Confirm navigation has stopped before binding another map")
            if self.localization:
                self.localization.bind(snapshot)
            self.current_map = {k:snapshot[k] for k in ('map_id', 'version', 'origin_wgs84')}
            self.map_reference_point = snapshot.get("reference_point", "base_link")

    def status(self, *_):
        value = self.execution.status()
        if value.get('error'):
            raise ValueError(value['error'])
        reference = value.get("coordinate_reference") or {}
        current = self.current_map
        antenna = (json.loads(self.localization.config_path.read_text()).get("antenna_xy_m", [0., 0.])
                   if self.localization else [0., 0.])
        matches = (
            current is not None and reference.get("frame_id") == "map"
            and reference.get("axes") == "east_north"
            and reference.get("origin_wgs84") == current["origin_wgs84"]
            and reference.get("map_id") == current["map_id"]
            and reference.get("version") == current["version"]
            and reference.get("map_offset_xy_m") == [0.0, 0.0]
            and reference.get("antenna_xy_m") == antenna
            and reference.get("reference_point") == self.map_reference_point
        )
        value = {**value, "coordinate_reference_matches_map": matches}
        if not self.chassis or not self.execution_enabled:
            value['chassis'] = {**(value.get('chassis') or {}), 'manual_controls': {}}
        if not self.execution_enabled:
            value["ready"] = False
            value["not_ready_reasons"] = [*value.get("not_ready_reasons", []), "scene_execution_disabled"]
        if not matches:
            value["ready"] = False
            value["not_ready_reasons"] = [*value.get("not_ready_reasons", []),
                                         "map_coordinate_reference_mismatch"]
        fusion = value.get("fusion")
        if isinstance(fusion, dict):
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
            raise ApiError(403, "Scene execution is disabled in this deployment profile")
        if not isinstance(request_id, str) or not re.fullmatch("[a-f0-9]{32}", request_id):
            raise ValueError("request_id needs 32 lowercase hex characters")
        with self.lock:
            record_path = self.run_dir / (request_id + ".json")
            if record_path.exists():
                if record_path.stat().st_size > MAX_REQUEST_BYTES:
                    raise ApiError(409, "Saved request exceeds the retention size limit")
                record = json.loads(record_path.read_text())
                if record["source_payload"] != source:
                    raise ApiError(409, "request_id was used for a different goal or policy")
                request = record["execution_payload"]
            else:
                if sum(1 for _ in self.run_dir.glob("*.json")) >= MAX_REQUEST_RECORDS:
                    raise ApiError(503, "Navigation request storage is full; archive completed records")
                request = build()
                encoded = json.dumps({"source_payload":source,"execution_payload":request}, allow_nan=False).encode()
                if len(encoded) > MAX_REQUEST_BYTES:
                    raise ApiError(413, "Navigation request record exceeds 2 MiB")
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
            raise ApiError(503, "Navigation is not ready: " + str(status.get("not_ready_reasons", [])))
        if (route.get("frame_id") != "map"
                or route.get("origin_wgs84") != (self.current_map or {}).get("origin_wgs84")
                or (self.current_map and any(route.get(k) != self.current_map[k] for k in ("map_id", "version")))):
            raise ApiError(409, "Route differs from the loaded map and localization reference")
        grade = status.get("localization_grade")
        if grade not in ("fixed", "float"):
            raise ApiError(503, "No accepted localization grade")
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

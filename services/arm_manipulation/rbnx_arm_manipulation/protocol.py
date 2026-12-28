"""Typed motion service boundary. A request ID reserves one physical dispatch."""
import time
import json
import os
from copy import deepcopy


def persist(component):
    if component.journal is None:
        return
    journal = component.journal
    journal.parent.mkdir(exist_ok=True, parents=True)
    temp = journal.with_suffix(".tmp")
    with temp.open("w") as stream:
        json.dump(component.requests, stream, allow_nan=False)
        stream.flush()
        os.fsync(stream.fileno())
    temp.replace(journal)


def invoke(component, method, request):
    if method in ("stop", "inspect"):
        result = getattr(component, method)()
    elif method == "plan_motion":
        result = component.plan_motion(request)
    elif method.startswith("move_to_"):
        key = request["request_id"].strip()
        with component.lock:
            if not key or len(key) > 128:
                raise ValueError("INVALID_ARGUMENT: request_id required")
            if key in component.requests:
                original, result = component.requests[key]
                if original != (method, request):
                    raise ValueError("REQUEST_CONFLICT: parameters changed")
                if result is None:
                    raise ValueError("OUTCOME_UNKNOWN: check arm before continuing")
                return _response(deepcopy(result))
            now = time.time()
            if not now < request["deadline_unix_s"] <= now + 300:
                raise ValueError("INVALID_ARGUMENT: invalid deadline")
            component.requests[key] = ((method, deepcopy(request)), None)
            persist(component)
            if time.time() >= request["deadline_unix_s"]:
                raise ValueError("INVALID_ARGUMENT: deadline elapsed before dispatch")
            payload = dict(request)
            if method == "move_to_named" and not payload.pop("clearance_valid"):
                payload.pop("clearance")
            result = getattr(component, method)(payload)
            component.requests[key] = ((method, deepcopy(request)), deepcopy(result))
            persist(component)
    else:
        result = getattr(component, method)(request)
    return _response(result)


def _response(result):
    if "state" in result:
        state = result["state"]
        result["outcome"] = ("PENDING_RESULT" if state in ("RUNNING", "PENDING", "CANCELING")
                             else "INDETERMINATE" if state == "OUTCOME_UNKNOWN" else "CONFIRMED")
        if state == "OUTCOME_UNKNOWN":
            result["state"] = "FAILED"
            result["error_code"] = "OUTCOME_UNKNOWN"
    return result

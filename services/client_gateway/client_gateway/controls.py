"""Motion ownership for a Gateway, serialized by the capability directory lock."""

from __future__ import annotations

import json
import logging
import time
from dataclasses import dataclass

from .errors import CommandError

log = logging.getLogger(__name__)
MOVE_REQUEST_MAX_AGE_MS = 5 * 60 * 1000
MOVE_REQUEST_FUTURE_SKEW_MS = 60 * 1000
MOVE_REQUEST_CAPACITY = 4096


@dataclass
class Operation:
    provider_id: str
    registration_id: str
    controller_id: str
    owner: str
    bounded: bool
    deadline: float = 0.0
    reason: str = ""


@dataclass
class MoveRequest:
    """The parameters and outcome of one accepted bounded move."""

    owner: str
    parameters: tuple[str, str | None, float, float]
    error: tuple[int, str] | None = None
    finished: bool = False


class Controls:
    def __init__(self):
        self.active: dict[str, Operation] = {}
        self.move_requests: dict[str, MoveRequest] = {}
        self.move_clock_ms = 0

    def move_retry(self, owner, request_id, parameters):
        issued_at = int(request_id.split("-", 1)[0])
        self.move_clock_ms = max(self.move_clock_ms, time.time_ns() // 1_000_000)
        oldest = self.move_clock_ms - MOVE_REQUEST_MAX_AGE_MS
        if not oldest <= issued_at <= self.move_clock_ms + MOVE_REQUEST_FUTURE_SKEW_MS:
            raise CommandError(422, "Move request timestamp is outside the retry window")
        for expired_id in list(self.move_requests):
            if int(expired_id.split("-", 1)[0]) < oldest:
                del self.move_requests[expired_id]
        record = self.move_requests.get(request_id)
        if record is None and len(self.move_requests) >= MOVE_REQUEST_CAPACITY:
            raise CommandError(429, "Too many recent move requests")
        if record is not None:
            if record.owner != owner:
                raise CommandError(409, "Move request ID belongs to another control operation")
            if record.parameters != parameters:
                raise CommandError(409, "Move request ID already has different parameters")
            if not record.finished:
                raise CommandError(409, "Move request is still executing")
            if record.error:
                raise CommandError(*record.error)
        return record is not None

    def forget_replaced(self, registrations):
        for provider, operation in list(self.active.items()):
            if provider in registrations and registrations[provider] != operation.registration_id:
                self.release(operation)

    def release(self, operation):
        # A late move acknowledgement can arrive after replacement and a new claim.
        if self.active.get(operation.provider_id) is operation:
            del self.active[operation.provider_id]

    def claim(self, entry, owner, *, moving, bounded=False):
        provider = entry.binding.provider_id
        current = self.active.get(provider)
        if moving and not owner:
            raise CommandError(422, "A control ID is required for movement")
        if current:
            if (current.registration_id != entry.binding.registration_id
                    or current.controller_id != entry.id or current.owner != owner
                    or current.bounded or (moving and current.reason)):
                raise CommandError(409, "This provider is controlled by another operation")
            return current
        operation = Operation(provider, entry.binding.registration_id, entry.id, owner, bounded)
        self.active[provider] = operation
        return operation

    def velocity(self, entry, owner, linear, lateral, angular, timeout):
        moving = bool(linear or lateral or angular)
        operation = self.claim(entry, owner, moving=moving)
        try:
            entry.channel.publish({"linear": {"x": linear, "y": lateral}, "angular": {"z": angular}})
        except Exception as exc:
            operation.deadline = 0.0
            operation.reason = "Stop could not be confirmed"
            raise CommandError(503, "Command publish failed") from exc
        if moving:
            operation.deadline = time.monotonic() + timeout
        else:
            self.release(operation)

    def velocity_for(self, entry):
        operation = self.active.get(entry.binding.provider_id)
        if (entry.binding.kind == "twist" and operation and not operation.bounded
                and operation.controller_id == entry.id
                and operation.registration_id == entry.binding.registration_id):
            return operation
        return None

    def stop(self, entry):
        operation = self.velocity_for(entry)
        if operation is None:
            return
        if entry.channel is not None:
            try:
                entry.channel.publish({"linear": {"x": 0.0, "y": 0.0}, "angular": {"z": 0.0}})
            except Exception:
                if not operation.reason:
                    log.warning("Could not stop controller %s", entry.id, exc_info=True)
            else:
                self.release(operation)
                return
        operation.deadline = 0.0
        operation.reason = "Stop could not be confirmed"


def move_request(forward_m, rotate_deg):
    return {"command": {
        "linear_x": 0.0, "linear_y": 0.0, "linear_z": 0.0,
        "angular_x": 0.0, "angular_y": 0.0, "angular_z": 0.0,
        "duration_sec": 0.0, "forward_m": forward_m, "rotate_deg": rotate_deg,
    }}


def check_move_response(result):
    status = result.get("status") if isinstance(result, dict) else getattr(result, "status", None)
    raw = status.get("data") if isinstance(status, dict) else getattr(status, "data", status)
    try:
        acknowledgement = json.loads(raw) if isinstance(raw, str) else raw
    except (ValueError, TypeError) as exc:
        raise ValueError("Move returned an invalid acknowledgment") from exc
    if (not isinstance(acknowledgement, dict) or acknowledgement.get("error")
            or acknowledgement.get("success") is False
            or str(acknowledgement.get("status", "")).lower()
            not in {"done", "completed", "success", "succeeded", "ok"}):
        reason = (acknowledgement.get("error") if isinstance(acknowledgement, dict)
                  else "invalid acknowledgment")
        raise ValueError(f"Move was not confirmed: {str(reason or 'unsuccessful acknowledgment')[:200]}")

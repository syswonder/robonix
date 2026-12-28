# SPDX-License-Identifier: Apache-2.0
# -*- coding: utf-8 -*-
"""Client for the internal ``robonix/primitive/jaka/rs485`` transport.

The JAKA controller allows one active jkrc session, so the gripper primitive
never logs in itself. The arm primitive owns the session and serves the raw
RS485 operations (configure/clear_signals/write/read_register) and the
extended-IO analog operations (extio_is_running/extio_read_ai/extio_write_ao)
over gRPC; this client is the gripper's only path to the controller's end
RS485 channel and extended-IO channels.
"""
from __future__ import annotations

import json

import grpc

from robonix_api import ATLAS
from robonix_api.atlas_types import Kind, Transport

import jaka_pb2
import robonix_contracts_pb2_grpc as contracts_grpc

RS485_CONTRACT = "robonix/primitive/jaka/rs485"
SIG_HOLDING = 3


class ArmBusy(RuntimeError):
    """The arm is moving; RS485 register polling is suppressed."""


class Rs485ClientError(RuntimeError):
    """The arm transport is unavailable or rejected an operation."""


class ArmRs485Client:
    """Atlas-connected client for the arm primitive's RS485 transport."""

    def __init__(self, provider, arm_provider_id: str, timeout_s: float = 10.0):
        self._provider = provider
        self._arm_provider_id = str(arm_provider_id)
        self._timeout_s = float(timeout_s)
        self._edge = None
        self._channel = None
        self._stub = None

    def connect(self) -> None:
        capability = ATLAS.find_unique_capability(
            contract_id=RS485_CONTRACT,
            provider_id=self._arm_provider_id,
            transport=Transport.GRPC,
            provider_kind=Kind.PRIMITIVE,
        )
        edge = self._provider.connect_capability(
            capability, RS485_CONTRACT, Transport.GRPC
        )
        channel = grpc.insecure_channel(edge.endpoint)
        self._edge = edge
        self._channel = channel
        self._stub = contracts_grpc.RobonixPrimitiveJakaRs485Stub(channel)

    def close(self) -> None:
        if self._channel is not None:
            self._channel.close()
        if self._edge is not None:
            self._edge.close()
        self._channel = None
        self._edge = None
        self._stub = None

    def _call(self, command: dict) -> dict:
        if self._stub is None:
            raise Rs485ClientError("arm RS485 transport is not connected")
        try:
            response = self._stub.Rs485(
                jaka_pb2.Rs485_Request(request_json=json.dumps(command)),
                timeout=self._timeout_s,
            )
        except grpc.RpcError as exc:
            raise Rs485ClientError(f"arm RS485 RPC failed: {exc}") from exc
        if not response.ok:
            if response.message.startswith("BUSY"):
                raise ArmBusy(response.message)
            raise Rs485ClientError(response.message or "arm RS485 call failed")
        try:
            result = json.loads(response.result_json or "{}")
        except json.JSONDecodeError as exc:
            raise Rs485ClientError("arm RS485 response is not valid JSON") from exc
        return result if isinstance(result, dict) else {}

    def configure(self, chn: int = 1, slave_id: int = 1,
                  baudrate: int = 115200) -> None:
        self._call({
            "op": "configure",
            "chn": int(chn),
            "slave_id": int(slave_id),
            "baudrate": int(baudrate),
        })

    def clear_signals(self) -> None:
        self._call({"op": "clear_signals"})

    def write_frame(self, payload: bytes) -> int:
        result = self._call({
            "op": "write",
            "payload_hex": bytes(payload).hex(),
        })
        return int(result.get("code", 0))

    def read_register(self, addr: int, sig_type: int = SIG_HOLDING,
                      retries: int = 2):
        result = self._call({
            "op": "read_register",
            "addr": int(addr),
            "sig_type": int(sig_type),
            "retries": int(retries),
        })
        value = result.get("value")
        return None if value is None else int(value)

    def extio_is_running(self) -> bool:
        result = self._call({"op": "extio_is_running"})
        return bool(result.get("running", False))

    def extio_read_ai(self, channel: int, submodule_id: int = 1) -> int | None:
        result = self._call({
            "op": "extio_read_ai",
            "channel": int(channel),
            "submodule_id": int(submodule_id),
        })
        if int(result.get("code", 0)) != 0:
            return None
        value = result.get("value")
        return None if value is None else int(value)

    def extio_write_ao(self, channel: int, value: float,
                       submodule_id: int = 1) -> int:
        result = self._call({
            "op": "extio_write_ao",
            "channel": int(channel),
            "value": float(value),
            "submodule_id": int(submodule_id),
        })
        return int(result.get("code", 0))

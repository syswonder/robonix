"""The motion backend uses only typed standard arm RPCs."""

from pathlib import Path

import yaml

from .arm_protocol import ArmProtocol
from .grpc_arm import arm_rpc


def load_yaml(path):
    with Path(path).open() as stream:
        data = yaml.safe_load(stream)
    if not isinstance(data, dict):
        raise ValueError(f"Expected a mapping in {path}")
    return data


class AtlasClient:
    def __init__(self, provider, bindings):
        self.arm_protocol = ArmProtocol(
            lambda method, arguments: arm_rpc(provider, bindings["arm"], method, arguments),
            max_age_s=bindings["arm_state_max_age_s"])

    def close(self):
        pass

    def call(self, group, method):
        if group != "arm":
            raise ValueError("Only standard arm primitives are supported")
        return self.arm_protocol.call(method)

    def exchange(self, group, method, payload):
        if group != "arm":
            raise ValueError("Only standard arm primitives are supported")
        return self.arm_protocol.exchange(method, payload)

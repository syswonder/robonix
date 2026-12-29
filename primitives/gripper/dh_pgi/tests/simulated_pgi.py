# SPDX-License-Identifier: MulanPSL-2.0
"""A byte-level PGI simulator. Tests never construct a real serial connection."""
import json
from unittest.mock import Mock

import pytest
from pgi_hand.protocol import crc16

from dh_pgi.hardware import Hardware


class Port:
    baudrate = 115200

    def __init__(self):
        self.slave_id = 1
        self.registers = {0x0200: 1, 0x0201: 1, 0x0202: 500, 0x0402: 0,
                          0x0101: 20, 0x0103: 500, 0x0104: 1}
        self.response = b""
        self.targets = []
        self.preparations = []
        self.reads = []
        self.failure = ""
        self.close = Mock()
        self.on_write = self.arrive
        self.on_read = lambda address: None

    def arrive(self, target):
        self.registers[0x0202] = target
        self.registers[0x0201] = 1

    def reset_input_buffer(self):
        self.response = b""

    def write(self, frame):
        assert len(frame) == 8 and frame[0] == self.slave_id
        assert crc16(frame[:-2]) == int.from_bytes(frame[-2:], "little")
        address = int.from_bytes(frame[2:4], "big")
        if frame[1] == 3:
            self.reads.append(address)
            self.on_read(address)
            if self.failure == "disconnect":
                raise OSError("disconnected")
            value = self.registers[address]
            body = bytes([self.slave_id, 3, 2]) + value.to_bytes(2, "big")
        else:
            assert frame[1] == 6 and address in (0x0100, 0x0101, 0x0103, 0x0104)
            target = int.from_bytes(frame[4:6], "big")
            if address == 0x0103:
                self.targets.append(target)
            else:
                self.preparations.append((address, target))
            if self.failure == "short":
                return 3
            if self.failure == "reject":
                body = bytes([self.slave_id, 0x86, 2])
            else:
                if address == 0x0100:
                    assert target == 1
                    self.registers[0x0200] = 1
                else:
                    self.registers[address] = target
                if address == 0x0103:
                    self.on_write(target)
                body = frame[:-2]
                if self.failure == "readback":
                    self.registers[address] += 1
                if self.failure == "echo":
                    body = body[:-1] + bytes([body[-1] ^ 1])
        self.response = body + crc16(body).to_bytes(2, "little")
        if self.failure == "crc" or (frame[1] == 6 and self.failure == "echo-crc"):
            self.response = self.response[:-1] + bytes([self.response[-1] ^ 1])
        if self.failure == "timeout" or (frame[1] == 6 and self.failure == "lost"):
            self.response = b""
        return len(frame)

    def read(self, size):
        chunk, self.response = self.response[:1], self.response[1:]
        return chunk


def settled(pgi):
    with pgi._state:
        assert pgi._state.wait_for(lambda: not pgi._worker, timeout=7)


@pytest.fixture(autouse=True)
def port(monkeypatch):
    fake = Port()
    monkeypatch.setattr("dh_pgi.hardware.serial.Serial", Mock(return_value=fake))
    return fake


@pytest.fixture
def settings(tmp_path):
    config = {
        "robot": {"host": "offline.invalid"},
        "motion": {"enabled": True, "speed_mm_s": 50,
                   "workspace_min_mm": [220, -90, -90], "workspace_max_mm": [630, 0, 620]},
        "tcp": {"flange_to_tcp_mm_deg": [0, 0, 174, 0, 0, 0], "measured_and_verified": True},
    }
    path = tmp_path / "installation.json"
    path.write_text(json.dumps(config))
    path.chmod(0o600)
    tmp_path.chmod(0o700)
    return {"calibration_config": str(path), "operation_dir": str(tmp_path),
            "serial_port": str(tmp_path / "fake-port"), "motion_enabled": True,
            "enable_opening": True, "require_task_owner": False}


@pytest.fixture
def pgi(settings, port):
    device = Hardware()
    device.initialize(settings)
    device.activate()
    yield device
    if not device.wait(0):
        port.failure = ""
        port.on_read = lambda address: None
        port.registers.update(Port().registers)
        if device._holding:
            port.registers[0x0201] = 2
        device.deactivate()

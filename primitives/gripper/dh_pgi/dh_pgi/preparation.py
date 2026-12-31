# SPDX-License-Identifier: MulanPSL-2.0
"""PGI normal initialization and volatile setpoints for an empty gripper."""
import time

from pgi_hand.motion import MotionRejected
from pgi_hand.protocol import CommandRejected, OutcomeUnknown, crc16, read_before_deadline, read_exact


def _write_once(port, slave, address, value, before_write):
    # Only single-direction initialization and the two percentage registers.
    if not ((address == 0x0100 and value == 1)
            or (address == 0x0101 and 20 <= value <= 100)
            or (address == 0x0104 and 1 <= value <= 100)):
        raise MotionRejected("Invalid PGI preparation register or value")
    body = bytes((slave, 6)) + address.to_bytes(2, "big") + value.to_bytes(2, "big")
    frame = body + crc16(body).to_bytes(2, "little")
    time.sleep(max(.002, 3.5 * 11 / port.baudrate))
    port.reset_input_buffer()
    port.write_timeout = .25
    before_write(address, value)
    if port.write(frame) != len(frame):
        raise OutcomeUnknown("Short PGI preparation write")
    deadline = time.monotonic() + .25
    header = read_exact(port, 2, deadline)
    if header == bytes((slave, 0x86)):
        reply = header + read_exact(port, 3, deadline)
        if crc16(reply[:-2]) == int.from_bytes(reply[-2:], "little"):
            raise CommandRejected(f"PGI rejected 0x{address:04x}: exception 0x{reply[2]:02x}")
    elif header == frame[:2] and header + read_exact(port, 6, deadline) == frame:
        return
    raise OutcomeUnknown(f"Invalid PGI echo for 0x{address:04x}")


def prepare(port, settings, hand, read_idle, before_write, deadline):
    slave = settings.slave_id
    if hand["initialization_raw"] == 0:
        _write_once(port, slave, 0x0100, 1, before_write)
        while True:
            time.sleep(.05)
            status = read_before_deadline(port, slave, 0x0200, .25, deadline)
            if status == 1:
                break
            if status not in (0, 2):
                raise OutcomeUnknown(f"Unexpected PGI initialization status {status}")
        hand = read_idle()
    for address, name in ((0x0101, "force_setpoint_percent"), (0x0104, "speed_setpoint_percent")):
        target = getattr(settings, name)
        if hand[name] != target:
            _write_once(port, slave, address, target, before_write)
            hand = read_idle()
            if hand[name] != target:
                raise OutcomeUnknown(f"PGI {name} readback {hand[name]} differs from {target}")
    settings.check_setpoints(hand)

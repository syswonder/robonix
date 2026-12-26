# SPDX-License-Identifier: MulanPSL-2.0
import math
import struct
import unittest

from lite3_quadruped.backends.protocol import decode, velocity_packets


class WireTests(unittest.TestCase):
    def test_native_layout(self):
        frame = bytearray(212)
        struct.pack_into("<III", frame, 0, 2305, 200, 1)
        for offset, value in [
            (36, 90.0),
            (60, -0.5),
            (92, 3.0),
            (140, 0.2),
            (180, 74.0),
            (204, 0.8),
        ]:
            struct.pack_into("<d", frame, offset, value)
        struct.pack_into("<I", frame, 172, 123)
        frame[168] = 1
        state = decode(frame)
        self.assertEqual(state.yaw_deg, 90.0)
        self.assertEqual(state.yaw_rate, -0.5)
        self.assertEqual(state.position, (3.0, 0.0, 0.0))
        self.assertEqual(state.velocity, (0.2, 0.0, 0.0))
        self.assertEqual(state.battery_level, 74.0)
        self.assertEqual(state.error_state, 123)
        self.assertTrue(state.is_charging)
        self.assertEqual(state.ultrasound, 0.8)
        for invalid in (frame[:-1], frame + bytes(8), frame[:10], bytes(212)):
            self.assertIsNone(decode(invalid))
        struct.pack_into("<d", frame, 36, math.nan)
        self.assertIsNone(decode(frame))

    def test_state_header_and_policy_layout(self):
        frame = bytearray(220)
        struct.pack_into("<IIIiii", frame, 0, 2305, 208, 1, 6, 5, 18)
        struct.pack_into("<d", frame, 44, 90)
        struct.pack_into("<id", frame, 184, 1, 74)
        self.assertIsNone(decode(frame))
        state = decode(frame, 220)
        self.assertEqual(
            (state.basic, state.gait, state.policy, state.motion), (6, 5, 18, 1)
        )
        self.assertEqual((state.yaw_deg, state.battery_level), (90, 74))
        for length, kind in ((208, 0), (200, 1)):
            struct.pack_into("<II", frame, 4, length, kind)
            self.assertIsNone(decode(frame, 220))

    def test_velocity(self):
        self.assertEqual(
            [struct.unpack("<IIId", p) for p in velocity_packets(0.1, -0.2, 0.3)],
            [(320, 8, 1, 0.1), (325, 8, 1, -0.2), (321, 8, 1, -0.3)],
        )
        with self.assertRaises(ValueError):
            velocity_packets(0.1, math.inf, 0.2)

    def test_auxiliary_frames(self):
        for code, fmt in ((2306, "12d"), (2309, "6d"), (0x010901, "I9f")):
            frame = struct.pack("<III", code, 0, 0) + bytes(struct.calcsize("<" + fmt))
            self.assertEqual(decode(frame)[0], code)

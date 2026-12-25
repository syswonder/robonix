# SPDX-License-Identifier: Apache-2.0
"""Unit tests for Lynx UDP packet framing and JSON payload parsing."""

import json
import unittest

from lynx_chassis.pkg_tool import (
    HEADER_STRUCT,
    JSON_FMT,
    SYNC,
    VERSION,
    build_json_pl,
    build_packet,
    parse_apdu,
)


class ProtocolTest(unittest.TestCase):
    def test_build_and_parse_round_trip(self):
        payload = build_json_pl({"X": 0.3, "Yaw": -0.4}, "Motion_Ctrl")
        packet = build_packet(payload, JSON_FMT, packet_id=7)

        sync, length, packet_id, fmt, index, version, reserved = (
            HEADER_STRUCT.unpack_from(packet)
        )
        self.assertEqual(sync, SYNC)
        self.assertEqual(length, len(payload))
        self.assertEqual(packet_id, 7)
        self.assertEqual(fmt, JSON_FMT)
        self.assertEqual(index, 0)
        self.assertEqual(version, VERSION)
        self.assertEqual(reserved, b"\x00" * 5)

        decoded = parse_apdu(packet)
        patrol = decoded["PatrolDevice"]
        self.assertEqual(patrol["Type"], 0x00100001)
        self.assertEqual(patrol["Command"], 0x00100002)
        self.assertEqual(patrol["Items"], {"X": 0.3, "Yaw": -0.4})

    def test_parse_accepts_utf8_bom_in_json_asdu(self):
        payload = b"\xef\xbb\xbf" + json.dumps(
            {"PatrolDevice": {"Items": {}}}
        ).encode("utf-8")
        packet = build_packet(payload, JSON_FMT, packet_id=0)

        self.assertEqual(parse_apdu(packet)["PatrolDevice"]["Items"], {})

    def test_parse_rejects_short_packet(self):
        with self.assertRaisesRegex(ValueError, "too short"):
            parse_apdu(b"\x00" * 8)

    def test_parse_rejects_invalid_sync_marker(self):
        payload = b"{}"
        packet = build_packet(payload, JSON_FMT, packet_id=0)
        corrupted = b"\x00\x00\x00\x00" + packet[4:]

        with self.assertRaisesRegex(ValueError, "invalid sync marker"):
            parse_apdu(corrupted)


if __name__ == "__main__":
    unittest.main()

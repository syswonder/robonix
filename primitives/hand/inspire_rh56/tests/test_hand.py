# SPDX-License-Identifier: MulanPSL-2.0
"""Hardware-free unit tests for the Inspire RH56 hand primitive.

Run from the package root (after build, with the package venv):
  rbnx-build/venv/bin/python -m unittest discover -s tests -v
"""
from __future__ import annotations

from types import SimpleNamespace
import unittest
from unittest import mock

from inspire_hand.hand import (
    InspireHandConfig,
    InspireRh56Hand,
    StateCache,
    build_axes,
)
from inspire_hand.modbus import Rh56Modbus, _crc_ok, _with_crc, crc16
from inspire_hand.validation import overlay_finger, overlay_joint


def _joint(name, value):
    return SimpleNamespace(name=name, value=value)


def _finger(finger, ftype, value):
    return SimpleNamespace(finger=finger, type=ftype, value=value)


class TestModbusCrc(unittest.TestCase):
    def test_crc16_check_value(self):
        # Standard Modbus CRC-16 check value for ASCII "123456789".
        self.assertEqual(crc16(b"123456789"), 0x4B37)

    def test_crc_roundtrip(self):
        frame = _with_crc(b"\x01\x03\x00\x06\x0c")
        self.assertTrue(_crc_ok(frame))
        self.assertFalse(_crc_ok(frame[:-1] + bytes([frame[-1] ^ 1])))


class TestAxes(unittest.TestCase):
    def test_default_order_and_slots(self):
        axes = build_axes()
        self.assertEqual(
            list(axes),
            [
                "thumb_bend",
                "thumb_rotate",
                "index_bend",
                "middle_bend",
                "ring_bend",
                "pinky_bend",
            ],
        )
        # Hardware slots: 0 pinky, 1 ring, 2 middle, 3 index, 4 thumb bend,
        # 5 thumb rotate.
        self.assertEqual(
            {name: axis.slot for name, axis in axes.items()},
            {
                "thumb_bend": 4,
                "thumb_rotate": 5,
                "index_bend": 3,
                "middle_bend": 2,
                "ring_bend": 1,
                "pinky_bend": 0,
            },
        )
        self.assertEqual([a.finger for a in axes.values()],
                         ["thumb", "thumb", "index", "middle", "ring", "pinky"])
        self.assertEqual([a.type for a in axes.values()],
                         ["bend", "oppose", "bend", "bend", "bend", "bend"])

    def test_bend_normalization(self):
        axis = build_axes()["index_bend"]
        # Contract bend: 0 = extended (raw open = 1000), 1 = flexed (raw 0).
        self.assertEqual(axis.norm_to_raw(0.0), 1000)
        self.assertEqual(axis.norm_to_raw(0.5), 500)
        self.assertEqual(axis.norm_to_raw(1.0), 0)
        self.assertAlmostEqual(axis.raw_to_norm(1000), 0.0)
        self.assertAlmostEqual(axis.raw_to_norm(0), 1.0)
        self.assertAlmostEqual(axis.raw_to_norm(250), 0.75)

    def test_raw_to_norm_clamps_outside_soft_range(self):
        axes = build_axes({"index_bend": [900, 100]})
        axis = axes["index_bend"]
        self.assertEqual(axis.norm_to_raw(0.0), 900)
        self.assertEqual(axis.norm_to_raw(1.0), 100)
        self.assertAlmostEqual(axis.raw_to_norm(950), 0.0)
        self.assertAlmostEqual(axis.raw_to_norm(50), 1.0)

    def test_polarity_swap(self):
        axis = build_axes({"thumb_rotate": [1000, 0]})["thumb_rotate"]
        self.assertEqual(axis.norm_to_raw(0.0), 1000)
        self.assertEqual(axis.norm_to_raw(1.0), 0)

    def test_invalid_range_overrides(self):
        for bad in (
            {"nope": [0, 1000]},
            {"index_bend": [0]},
            {"index_bend": [0, 0]},
            {"index_bend": [0, 1001]},
            {"index_bend": [-1, 1000]},
            {"index_bend": [0.0, 1000]},
            {"index_bend": [True, 1000]},
        ):
            with self.assertRaises(ValueError, msg=repr(bad)):
                build_axes(bad)
        with self.assertRaises(ValueError):
            build_axes(["not", "a", "mapping"])  # type: ignore[arg-type]


class TestConfig(unittest.TestCase):
    def test_defaults(self):
        cfg = InspireHandConfig.from_config({})
        self.assertEqual(cfg.port, "/dev/ttyUSB0")
        self.assertEqual(cfg.baudrate, 115200)
        self.assertEqual(cfg.slave_id, 1)
        self.assertEqual(cfg.publish_rate_hz, 10.0)
        self.assertEqual(cfg.init_force_g, 100)
        self.assertEqual(cfg.max_force_g, 1000)
        self.assertEqual(cfg.max_speed_raw, 1000)

    def test_init_force_null_disables(self):
        self.assertIsNone(
            InspireHandConfig.from_config({"init_force_g": None}).init_force_g
        )

    def test_axis_ranges_normalized(self):
        cfg = InspireHandConfig.from_config(
            {"axis_angle_ranges": {"index_bend": [900, 100]}}
        )
        self.assertEqual(cfg.axis_angle_ranges["index_bend"], (900, 100))
        self.assertEqual(cfg.axis_angle_ranges["pinky_bend"], (1000, 0))

    def test_invalid_configs(self):
        for bad in (
            {"slave_id": 0},
            {"slave_id": 248},
            {"baudrate": "115200"},
            {"publish_rate_hz": 0},
            {"max_force_g": 0},
            {"max_speed_raw": 1001},
            {"init_force_g": 1001},
            {"init_force_g": -1},
            {"init_force_g": 300, "max_force_g": 200},
            {"port": ""},
            {"axis_angle_ranges": {"bogus": [0, 1]}},
        ):
            with self.assertRaises(ValueError, msg=repr(bad)):
                InspireHandConfig.from_config(bad)


class TestValidation(unittest.TestCase):
    KNOWN = ["thumb_bend", "thumb_rotate", "index_bend"]
    PAIRS = {
        ("thumb", "bend"): ("thumb_bend",),
        ("thumb", "oppose"): ("thumb_rotate",),
        ("index", "bend"): ("index_bend",),
    }

    def test_joint_accepts_subset(self):
        out = overlay_joint([_joint("index_bend", 0.25)], self.KNOWN)
        self.assertEqual(out, {"index_bend": 0.25})

    def test_joint_rejections(self):
        cases = [
            [],
            [_joint("nope", 0.5)],
            [_joint("index_bend", 0.5), _joint("index_bend", 0.6)],
            [_joint("index_bend", 1.0001)],
            [_joint("index_bend", -0.1)],
            [_joint("index_bend", float("nan"))],
            [_joint("index_bend", float("inf"))],
        ]
        for items in cases:
            with self.assertRaises(ValueError, msg=repr(items)):
                overlay_joint(items, self.KNOWN)

    def test_finger_accepts_subset(self):
        out = overlay_finger([_finger("thumb", "oppose", 1.0)], self.PAIRS)
        self.assertEqual(out, {("thumb", "oppose"): 1.0})

    def test_finger_rejections(self):
        cases = [
            [],
            [_finger("", "bend", 0.5)],
            [_finger("index", "sway", 0.5)],          # closed-set type, absent
            [_finger("index", "curl", 0.5)],          # type outside closed set
            [_finger("pinky", "bend", 0.5)],          # pair absent on this hand
            [_finger("index", "bend", 0.2), _finger("index", "bend", 0.3)],
            [_finger("index", "bend", 1.5)],
            [_finger("index", "bend", float("nan"))],
        ]
        for items in cases:
            with self.assertRaises(ValueError, msg=repr(items)):
                overlay_finger(items, self.PAIRS)


class FakeBus:
    """In-memory register file standing in for Rh56Modbus (hardware-free)."""

    def __init__(self, angle, force, speed, error):
        self.regs = {
            Rh56Modbus.REG_ANGLE_ACT: list(angle),
            Rh56Modbus.REG_FORCE_SET: list(force),
            Rh56Modbus.REG_SPEED_SET: list(speed),
            Rh56Modbus.REG_ERROR: list(error),
        }
        self.writes = []

    def read_registers(self, addr, count=6):
        return list(self.regs[addr][:count])

    def write_registers(self, addr, values):
        self.writes.append((addr, list(values)))
        self.regs[addr] = list(values)


# Slot order: pinky, ring, middle, index, thumb_bend, thumb_rotate.
INIT_ANGLE = [495, 399, 99, 299, 750, 71]
INIT_FORCE = [500, 500, 500, 500, 500, 259]


def _make_hand(**cfg_kwargs):
    cfg_kwargs.setdefault("init_force_g", None)
    cfg = InspireHandConfig.from_config(cfg_kwargs)
    bus = FakeBus(
        INIT_ANGLE,
        INIT_FORCE,
        [100, 200, 300, 400, 600, 700],
        [0, 0, 0, 0, 0, 0],
    )
    hand = InspireRh56Hand(bus, cfg)
    hand._initialise_hardware()
    return hand, bus


class SequencedAngleBus(FakeBus):
    """FakeBus returning a sequence of ANGLE_ACT snapshots for read_state."""

    def __init__(self, angles, error):
        super().__init__(angles[0], INIT_FORCE, [0] * 6, error)
        self.angle_reads = [list(a) for a in angles]

    def read_registers(self, addr, count=6):
        if addr == Rh56Modbus.REG_ANGLE_ACT and self.angle_reads:
            if len(self.angle_reads) > 1:
                return self.angle_reads.pop(0)
            return list(self.angle_reads[0])
        return super().read_registers(addr, count)


class TestHandLogic(unittest.TestCase):
    def test_partial_move_holds_unlisted_raw(self):
        # Soft range narrower than the current pose: the unlisted axes must
        # keep their exact raw targets, not be clamped into the soft range.
        hand, bus = _make_hand(
            axis_angle_ranges={"index_bend": [100, 200]}
        )
        self.assertEqual(bus.writes, [])  # init_force_g=None: no writes at init
        hand.move_joint({"index_bend": 1.0})
        self.assertEqual(len(bus.writes), 1)
        addr, values = bus.writes[0]
        self.assertEqual(addr, Rh56Modbus.REG_ANGLE_SET)
        # index_bend range [100, 200]: norm 1.0 -> raw 200; all other slots
        # keep their exact seeded raw values (299 was outside [100, 200]).
        self.assertEqual(values, [495, 399, 99, 200, 750, 71])

    def test_thumb_rotate_and_bend_mapping(self):
        hand, bus = _make_hand()
        hand.move_joint({"thumb_rotate": 1.0, "thumb_bend": 0.0})
        self.assertEqual(
            bus.regs[Rh56Modbus.REG_ANGLE_SET],
            [495, 399, 99, 299, 1000, 1000],
        )

    def test_partial_torque_limit_update(self):
        hand, bus = _make_hand(max_force_g=1000)
        hand.set_torque_limits({"thumb_rotate": 0.5})
        self.assertEqual(
            bus.regs[Rh56Modbus.REG_FORCE_SET],
            [500, 500, 500, 500, 500, 500],
        )
        hand.set_torque_limits({"index_bend": 0.25})
        self.assertEqual(
            bus.regs[Rh56Modbus.REG_FORCE_SET],
            [500, 500, 500, 250, 500, 500],
        )

    def test_partial_speed_limit_update(self):
        hand, bus = _make_hand(max_speed_raw=1000)
        hand.set_speed_limits({"index_bend": 0.8})
        self.assertEqual(
            bus.regs[Rh56Modbus.REG_SPEED_SET],
            [100, 200, 300, 800, 600, 700],
        )

    def test_init_force_ceiling_written_without_motion(self):
        hand, bus = _make_hand(init_force_g=100)
        self.assertEqual(
            bus.writes, [(Rh56Modbus.REG_FORCE_SET, [100] * 6)]
        )
        self.assertNotIn(Rh56Modbus.REG_ANGLE_SET, bus.regs)

    def test_decode_error_maps_slots_to_axis_names(self):
        hand, _ = _make_hand()
        self.assertEqual(hand.decode_error([0] * 6), [])
        faults = hand.decode_error([1, 0, 0, 0, 2, 0])
        self.assertEqual(len(faults), 2)
        self.assertTrue(faults[0].startswith("thumb_bend: ERROR register 2"))
        self.assertTrue(faults[1].startswith("pinky_bend: ERROR register 1"))

    def test_read_state_stationary(self):
        cfg = InspireHandConfig.from_config({"init_force_g": None})
        bus = SequencedAngleBus([INIT_ANGLE, INIT_ANGLE], [0] * 6)
        hand = InspireRh56Hand(bus, cfg)
        with mock.patch("inspire_hand.hand.time.sleep"):
            values, sampled_at, moving, faults = hand.read_state()
        self.assertEqual(
            list(values),
            [
                "thumb_bend",
                "thumb_rotate",
                "index_bend",
                "middle_bend",
                "ring_bend",
                "pinky_bend",
            ],
        )
        self.assertAlmostEqual(values["thumb_bend"], 0.25)
        self.assertGreater(sampled_at, 0.0)
        self.assertFalse(moving)
        self.assertEqual(faults, [])

    def test_read_state_moving_and_faults(self):
        cfg = InspireHandConfig.from_config({"init_force_g": None})
        moved = list(INIT_ANGLE)
        moved[3] += 5  # index_bend slot
        bus = SequencedAngleBus([INIT_ANGLE, moved], [0, 0, 0, 0, 1, 0])
        hand = InspireRh56Hand(bus, cfg)
        with mock.patch("inspire_hand.hand.time.sleep"):
            values, _, moving, faults = hand.read_state()
        self.assertTrue(moving)
        self.assertAlmostEqual(values["index_bend"], (1000 - 299) / 1000)
        self.assertEqual(len(faults), 1)
        self.assertTrue(faults[0].startswith("thumb_bend: ERROR register 1"))
        self.assertEqual(hand.last_error_raw, [0, 0, 0, 0, 1, 0])


class TestStateCache(unittest.TestCase):
    def test_publish_and_wait_next(self):
        cache = StateCache()
        seq, raw = cache.wait_next(0, timeout=0.01)
        self.assertEqual((seq, raw), (0, None))
        cache.publish([1, 2, 3, 4, 5, 6])
        seq, raw = cache.latest(timeout=0.01)
        self.assertEqual(seq, 1)
        self.assertEqual(raw, [1, 2, 3, 4, 5, 6])
        seq2, raw2 = cache.wait_next(1, timeout=0.01)
        self.assertEqual(seq2, 1)
        self.assertEqual(raw2, [1, 2, 3, 4, 5, 6])


if __name__ == "__main__":
    unittest.main()

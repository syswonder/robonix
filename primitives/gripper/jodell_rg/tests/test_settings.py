# SPDX-License-Identifier: MulanPSL-2.0
import unittest

from jodell_gripper.settings import Settings, setting

BASE = {"model": "RG75-300", "width_calibration": [[0, 0.040], [200, 0.010]]}


class SettingsTest(unittest.TestCase):
    def test_defaults(self):
        s = Settings.parse(BASE)
        self.assertEqual((s.port, s.baud, s.slave), ("/dev/ttyUSB0", 115200, 9))
        self.assertEqual(s.topic("state"), "/jodell_gripper/state")
        self.assertEqual(s.force_range_n, (40.0, 300.0))

    def test_rejects(self):
        for bad in ({}, {"model": "RG75-300"}, {**BASE, "model": "RG99"},
                    {**BASE, "width_calibration": [[0, 0.04]]},
                    {**BASE, "width_calibration": [[0, 0.01], [200, 0.04]]},
                    {**BASE, "width_calibration": [[0, 0.04], [0, 0.01]]},
                    {**BASE, "width_calibration": [[0, 0.04], [256, 0.01]]},
                    {**BASE, "width_calibration": [[100, 0.0], [200, -0.01]]},
                    {**BASE, "baud": 4800}, {**BASE, "slave": 0},
                    {**BASE, "rate_hz": 1}, {**BASE, "force": 256}, {**BASE, "speed": 1.5},
                    {**BASE, "activate_on_start": "yes"}, {**BASE, "topic_prefix": "g"},
                    {**BASE, "stroke": 0.075}):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                Settings.parse(bad)


class WidthTest(unittest.TestCase):
    def test_round_trip(self):
        s = Settings.parse(BASE)
        self.assertAlmostEqual(s.max_width_m, 0.040)
        self.assertAlmostEqual(s.width_of(200), 0.010)
        self.assertEqual(s.position_of(0.025), 100)
        self.assertEqual(s.position_of(s.width_of(37)), 37)

    def test_fingertips_that_meet_early(self):
        s = Settings.parse({**BASE, "width_calibration": [[0, 0.040], [200, 0.005]]})
        self.assertEqual(s.min_width_m, 0.0)  # 255 extrapolates below zero
        self.assertEqual(s.position_of(0.0), 229)  # where the fingertips meet
        wide = Settings.parse({**BASE, "width_calibration": [[0, 0.080], [255, 0.005]]})
        self.assertAlmostEqual(wide.min_width_m, 0.005)


class RelativeSettingTest(unittest.TestCase):
    def test_mapping(self):
        self.assertEqual(setting(0.0, 48, "speed"), 48)
        self.assertEqual(setting(1.0, 48, "speed"), 255)
        self.assertEqual(setting(0.5, 48, "speed"), 128)

    def test_rejects(self):
        for bad in (-0.1, 1.01, float("nan"), float("inf")):
            with self.subTest(bad=bad), self.assertRaises(ValueError):
                setting(bad, 48, "speed")


if __name__ == "__main__":
    unittest.main()

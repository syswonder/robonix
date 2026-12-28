# SPDX-License-Identifier: Apache-2.0
"""Readers against a fake sysfs: the Orin Nano Super fixture plus tmp trees."""
from __future__ import annotations

import builtins
import os
import subprocess
import tempfile
import unittest
from pathlib import Path
from unittest import mock

from jetson_health import sysfs
from jetson_health.config import THERMAL_UNAVAILABLE, UNKNOWN
from tests.support import ORIN_NANO_SUPER, settings_for, write_rail, write_zone

HWMON = "sys/bus/i2c/drivers/ina3221/1-0040/hwmon/hwmon1"


def by_name(readings):
    return {r.name: r for r in readings}


class FixtureThermalTest(unittest.TestCase):
    def test_default_whitelist_reads_millidegrees(self):
        readings = sysfs.read_thermal(settings_for(ORIN_NANO_SUPER))
        self.assertEqual(
            [r.name for r in readings],
            ["cpu-thermal", "gpu-thermal", "soc0-thermal", "soc1-thermal", "soc2-thermal", "tj-thermal"],
        )
        self.assertAlmostEqual(by_name(readings)["cpu-thermal"].temp_c, 45.5)
        self.assertAlmostEqual(by_name(readings)["tj-thermal"].temp_c, 46.0)

    def test_thermal_readings_carry_only_temperature(self):
        for r in sysfs.read_thermal(settings_for(ORIN_NANO_SUPER)):
            self.assertEqual((r.voltage, r.current_a, r.battery_percent), (UNKNOWN,) * 3)

    def test_cooling_devices_are_ignored(self):
        names = [r.name for r in sysfs.read_thermal(settings_for(ORIN_NANO_SUPER, thermal_prefixes=["pwm", "cpu"]))]
        self.assertEqual(names, ["cpu-thermal"])

    def test_powered_off_cv_zone_reports_unknown(self):
        readings = by_name(sysfs.read_thermal(settings_for(ORIN_NANO_SUPER, thermal_prefixes=["cv", "cpu"])))
        for name in ("cv0-thermal", "cv1-thermal", "cv2-thermal"):
            self.assertEqual(readings[name].temp_c, UNKNOWN)
        self.assertAlmostEqual(readings["cpu-thermal"].temp_c, 45.5)
        self.assertNotIn(THERMAL_UNAVAILABLE, readings)


class TmpThermalTest(unittest.TestCase):
    def setUp(self):
        self._tmp = tempfile.TemporaryDirectory()
        self.root = Path(self._tmp.name)

    def tearDown(self):
        self._tmp.cleanup()

    def test_out_of_window_and_unreadable_values_are_unknown(self):
        write_zone(self.root, 0, "cpu-thermal", "200000")
        write_zone(self.root, 1, "gpu-thermal", "-50000")
        write_zone(self.root, 2, "soc0-thermal", "garbage")
        write_zone(self.root, 3, "soc1-thermal", None)
        write_zone(self.root, 4, "tj-thermal", "150000")
        readings = by_name(sysfs.read_thermal(settings_for(self.root)))
        for name in ("cpu-thermal", "gpu-thermal", "soc0-thermal", "soc1-thermal"):
            self.assertEqual(readings[name].temp_c, UNKNOWN, name)
        self.assertEqual(readings["tj-thermal"].temp_c, 150.0)
        self.assertNotIn(THERMAL_UNAVAILABLE, readings)

    def test_window_is_configurable(self):
        write_zone(self.root, 0, "cpu-thermal", "90000")
        readings = sysfs.read_thermal(settings_for(self.root, temp_max_c=80.0))
        self.assertEqual(readings[0].temp_c, UNKNOWN)

    def test_no_usable_zone_adds_unavailable_marker(self):
        write_zone(self.root, 0, "cpu-thermal", "-256000")
        write_zone(self.root, 1, "gpu-thermal", "bad")
        names = [r.name for r in sysfs.read_thermal(settings_for(self.root))]
        self.assertEqual(names, ["cpu-thermal", "gpu-thermal", THERMAL_UNAVAILABLE])

    def test_no_whitelisted_zone_adds_unavailable_marker(self):
        write_zone(self.root, 0, "cv0-thermal", "40000")
        readings = sysfs.read_thermal(settings_for(self.root))
        self.assertEqual([r.name for r in readings], [THERMAL_UNAVAILABLE])
        self.assertEqual(readings[0].temp_c, UNKNOWN)

    def test_missing_thermal_class_reports_only_marker(self):
        snap = sysfs.snapshot(settings_for(self.root))
        self.assertEqual([r.name for r in snap.readings], [THERMAL_UNAVAILABLE])
        self.assertEqual(snap.voltage, UNKNOWN)

    def test_zones_sorted_numerically_and_duplicates_disambiguated(self):
        write_zone(self.root, 10, "cpu-thermal", "41000")
        write_zone(self.root, 2, "cpu-thermal", "40000")
        names = [r.name for r in sysfs.read_thermal(settings_for(self.root))]
        self.assertEqual(names, ["cpu-thermal", "cpu-thermal@thermal_zone10"])

    def test_prefix_match_is_case_insensitive(self):
        write_zone(self.root, 0, "CPU-therm", "40000")
        self.assertEqual(sysfs.read_thermal(settings_for(self.root))[0].name, "CPU-therm")


class PowerTest(unittest.TestCase):
    def test_fixture_rails_in_volts_and_amps(self):
        rails = sysfs.read_power(settings_for(ORIN_NANO_SUPER))
        self.assertEqual([r.name for r in rails], ["VDD_IN", "VDD_CPU_GPU_CV", "VDD_SOC"])
        vdd_in = rails[0]
        self.assertAlmostEqual(vdd_in.voltage, 5.08)
        self.assertAlmostEqual(vdd_in.current_a, 1.21)
        self.assertEqual((vdd_in.temp_c, vdd_in.battery_percent), (UNKNOWN, UNKNOWN))

    def test_summation_channel_without_current_is_skipped(self):
        names = [r.name for r in sysfs.read_power(settings_for(ORIN_NANO_SUPER))]
        self.assertNotIn("sum of shunt voltages", names)

    def test_snapshot_top_level_fields(self):
        snap = sysfs.snapshot(settings_for(ORIN_NANO_SUPER))
        self.assertAlmostEqual(snap.voltage, 5.08)
        self.assertIs(snap.charging, False)
        self.assertEqual(snap.remaining_s, -1)
        self.assertTrue(all(r.battery_percent == UNKNOWN for r in snap.readings))
        self.assertEqual(len(snap.readings), 9)

    def test_input_rail_is_configurable(self):
        snap = sysfs.snapshot(settings_for(ORIN_NANO_SUPER, input_rail="VDD_SOC"))
        self.assertAlmostEqual(snap.voltage, 5.076)
        snap = sysfs.snapshot(settings_for(ORIN_NANO_SUPER, input_rail="VDD_MISSING"))
        self.assertEqual(snap.voltage, UNKNOWN)

    def test_no_power_monitor_reports_no_rails(self):
        with tempfile.TemporaryDirectory() as tmp:
            write_zone(Path(tmp), 0, "cpu-thermal", "40000")
            snap = sysfs.snapshot(settings_for(Path(tmp)))
        self.assertEqual([r.name for r in snap.readings], ["cpu-thermal"])
        self.assertEqual(snap.voltage, UNKNOWN)

    def test_unreadable_rail_values_are_unknown(self):
        with tempfile.TemporaryDirectory() as tmp:
            hwmon = Path(tmp) / HWMON
            write_rail(hwmon, 1, "VDD_IN", "oops", "900")
            write_rail(hwmon, 2, "VDD_SOC", "5000", "x")
            rails = by_name(sysfs.read_power(settings_for(Path(tmp))))
        self.assertEqual(rails["VDD_IN"].voltage, UNKNOWN)
        self.assertAlmostEqual(rails["VDD_IN"].current_a, 0.9)
        self.assertEqual(rails["VDD_SOC"].current_a, UNKNOWN)


class SymlinkLayoutTest(unittest.TestCase):
    """Real sysfs exposes zones and i2c devices as symlinks into /sys/devices."""

    def test_symlinked_zone_and_device_dirs_are_followed(self):
        with tempfile.TemporaryDirectory() as tmp:
            root = Path(tmp)
            devices = root / "sys/devices/virtual"
            write_zone(devices, 0, "cpu-thermal", "41000")
            write_rail(devices / "i2c/1-0040/hwmon/hwmon1", 1, "VDD_IN", "5000", "1000")
            thermal = root / "sys/class/thermal"
            thermal.mkdir(parents=True)
            (thermal / "thermal_zone0").symlink_to(devices / "sys/class/thermal/thermal_zone0")
            driver = root / "sys/bus/i2c/drivers/ina3221"
            driver.mkdir(parents=True)
            (driver / "1-0040").symlink_to(devices / "i2c/1-0040")
            snap = sysfs.snapshot(settings_for(root))
        self.assertEqual([r.name for r in snap.readings], ["cpu-thermal", "VDD_IN"])
        self.assertEqual(snap.voltage, 5.0)


class ReadOnlyTest(unittest.TestCase):
    def test_snapshot_never_writes_or_spawns(self):
        real_open = builtins.open

        def guarded_open(file, mode="r", *args, **kwargs):
            if any(flag in mode for flag in "wax+"):
                raise AssertionError(f"write attempt: {file} {mode}")
            return real_open(file, mode, *args, **kwargs)

        def forbidden(*args, **kwargs):
            raise AssertionError("external process started")

        with mock.patch("builtins.open", guarded_open), \
                mock.patch.object(subprocess, "Popen", forbidden), \
                mock.patch.object(os, "system", forbidden):
            snap = sysfs.snapshot(settings_for(ORIN_NANO_SUPER))
        self.assertEqual(len(snap.readings), 9)


if __name__ == "__main__":
    unittest.main()

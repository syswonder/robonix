"""Odometry guard regressions for timestamp bunching and genuine faults."""
import math
import unittest

from mapping_rbnx.slam_guard import OdomJumpGuard


class OdomGuardTests(unittest.TestCase):
    def test_timestamp_bursts_do_not_stop_slow_motion(self):
        # Alternating delivery gaps: source motion remains steady even when
        # adjacent reported timestamps bunch together. No hardware log needed.
        for period in (.005, .01, .02, .1):
            with self.subTest(period=period):
                guard = OdomJumpGuard()
                previous = None
                legacy_faults = 0
                for i in range(80):
                    stamp = 1. + i * period + (period - .0001 if i % 2 == 0 else 0.)
                    pose = (.2 * i * period, 0., .3 * i * period)
                    self.assertIsNone(guard.update(stamp, pose))
                    if previous is not None:
                        t, old = previous
                        linear = abs(pose[0] - old[0]) / (stamp - t)
                        angular = abs(pose[2] - old[2]) / (stamp - t)
                        legacy_faults += linear > 2. or angular > 3.
                    previous = (stamp, pose)
                self.assertGreater(legacy_faults, 0)

    def test_regular_sampling_supports_different_rates_and_limits(self):
        for period in (.001, .01, .05, .2):
            for max_speed, max_yaw_rate in ((.4, .6), (2., 3.), (6., 8.)):
                with self.subTest(period=period, limits=(max_speed, max_yaw_rate)):
                    guard = OdomJumpGuard(max_speed, max_yaw_rate)
                    for i in range(100):
                        self.assertIsNone(guard.update(1. + i * period,
                            (.5 * max_speed * i * period, 0., .5 * max_yaw_rate * i * period)))

    def test_large_translation_reset_is_rejected_without_waiting_for_window(self):
        guard = OdomJumpGuard()
        guard.update(1., (0., 0., 0.))
        self.assertIn('odometry reset', guard.update(1.001, (.5, 0., 0.)))

    def test_large_yaw_reset_is_rejected_without_waiting_for_window(self):
        guard = OdomJumpGuard()
        guard.update(1., (0., 0., 0.))
        self.assertIn('odometry reset', guard.update(1.001, (0., 0., .5)))

    def test_sustained_overspeed_is_rejected_by_window(self):
        for linear, angular in ((3., 0.), (0., 4.)):
            with self.subTest(linear=linear, angular=angular):
                guard = OdomJumpGuard()
                faults = [guard.update(i * .005, (linear * i * .005, 0., angular * i * .005))
                          for i in range(21)]
                self.assertTrue(any(faults))
                self.assertTrue(any(faults[:12]), 'sustained fault must be found within ~50 ms')

    def test_slow_motion_can_cross_yaw_wrap(self):
        guard = OdomJumpGuard()
        for i in range(41):
            yaw = math.pi - .05 + .5 * i * .005
            yaw = math.atan2(math.sin(yaw), math.cos(yaw))
            self.assertIsNone(guard.update(i * .005, (.2 * i * .005, 0., yaw)))

    def test_duplicate_stamp_does_not_replace_last_valid_pose(self):
        guard = OdomJumpGuard()
        guard.update(1., (0., 0., 0.))
        self.assertIsNone(guard.update(1., (1., 0., 0.)))
        self.assertIn('odometry reset', guard.update(1.001, (1., 0., 0.)))

    def test_time_backwards_is_rejected(self):
        guard = OdomJumpGuard()
        guard.update(2., (0., 0., 0.))
        self.assertIn('backwards', guard.update(1., (0., 0., 0.)))

    def test_nonfinite_data_is_rejected_without_polluting_history(self):
        for value in (float('nan'), float('inf')):
            for field in range(4):
                with self.subTest(value=value, field=field):
                    guard = OdomJumpGuard()
                    guard.update(1., (0., 0., 0.))
                    values = [1.01, 0., 0., 0.]
                    values[field] = value
                    self.assertIn('nonfinite', guard.update(values[0], tuple(values[1:])))
                    self.assertIsNone(guard.update(1.02, (0., 0., 0.)))

    def test_sparse_odometry_keeps_actual_elapsed_time(self):
        guard = OdomJumpGuard()
        self.assertIsNone(guard.update(1., (0., 0., 0.)))
        self.assertIsNone(guard.update(2., (1., 0., 0.)))
        self.assertIn('odometry reset', guard.update(3., (4., 0., 0.)))

    def test_guard_history_is_bounded_by_time_window(self):
        guard = OdomJumpGuard()
        for i in range(2000):
            self.assertIsNone(guard.update(i * .005, (.2 * i * .005, 0., 0.)))
        self.assertLessEqual(len(guard.history), 12)

    def test_new_session_starts_with_no_history(self):
        guard = OdomJumpGuard()
        guard.update(100., (100., 0., 0.))
        fresh = OdomJumpGuard()
        self.assertIsNone(fresh.update(0., (0., 0., 0.)))

    def test_invalid_interval_is_rejected(self):
        for interval in (0, -1, float('nan'), float('inf')):
            with self.subTest(interval=interval):
                with self.assertRaises(ValueError):
                    OdomJumpGuard(min_interval_s=interval)


if __name__ == '__main__':
    unittest.main()

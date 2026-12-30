# SPDX-License-Identifier: Apache-2.0
from types import SimpleNamespace
from unittest import TestCase
from unittest.mock import Mock, patch

from r550_chassis.motion import command, execute


def twist():
    return SimpleNamespace(
        linear=SimpleNamespace(x=0.0), angular=SimpleNamespace(z=0.0)
    )


class Motion(TestCase):
    def setUp(self):
        self.msg = SimpleNamespace(
            forward_m=0.0,
            rotate_deg=0.0,
            linear_x=0.0,
            linear_y=0.0,
            linear_z=0.0,
            angular_x=0.0,
            angular_y=0.0,
            angular_z=0.0,
            duration_sec=0.0,
        )
        self.pub = Mock()
        self.stop = Mock()
        self.stop.is_set.return_value = False

    def test_distance_precedes_angle(self):
        self.msg.forward_m = -0.6
        self.msg.rotate_deg = 90
        self.assertEqual(command(self.msg), (-0.3, 0.0, 2.0))
        self.msg.forward_m = 0.0
        self.assertEqual(command(self.msg)[:2], (0.0, 0.6))

    def test_velocity_limits(self):
        self.msg.linear_x = 8
        self.msg.angular_z = -8
        self.assertEqual(command(self.msg), (0.5, -1.0, 1.0))

    def test_invalid(self):
        for k, v in [
            ("forward_m", 9),
            ("duration_sec", -1),
            ("linear_y", 1),
            ("angular_z", float("nan")),
            ("rotate_deg", float("inf")),
        ]:
            with self.subTest(field=k), self.assertRaises(ValueError):
                command(SimpleNamespace(**{**vars(self.msg), k: v}))

    def test_deactivation(self):
        self.msg.linear_x = 0.2
        self.stop.is_set.side_effect = [False, True]
        with self.assertRaises(RuntimeError):
            execute(self.msg, self.pub, twist, self.stop, None, Mock())
        self.assertEqual(
            [c.args[0].linear.x for c in self.pub.publish.call_args_list], [0.2, 0.0]
        )

    def test_cancel(self):
        context = Mock()
        context.is_active.return_value = False
        with self.assertRaises(RuntimeError):
            execute(self.msg, self.pub, twist, self.stop, context, Mock())
        self.pub.publish.assert_called_once_with(twist())

    @patch("r550_chassis.motion.time.monotonic", side_effect=[0, 0, 0.06])
    def test_cancel_during_last_wait(self, _):
        self.msg.linear_x = 0.2
        self.msg.duration_sec = 0.05
        context = Mock()
        context.is_active.return_value = True

        def cancel(_):
            context.is_active.return_value = False

        self.stop.wait.side_effect = cancel
        with self.assertRaisesRegex(RuntimeError, "interrupted"):
            execute(self.msg, self.pub, twist, self.stop, context, Mock())
        self.assertEqual(
            [c.args[0].linear.x for c in self.pub.publish.call_args_list], [0.2, 0.0]
        )

    @patch("r550_chassis.motion.time.monotonic", side_effect=[0, 0, 0.06])
    def test_completion(self, _):
        self.msg.linear_x = 0.2
        self.msg.duration_sec = 0.05
        context = Mock()
        context.is_active.return_value = True
        execute(self.msg, self.pub, twist, self.stop, context, Mock())
        self.assertEqual(
            [c.args[0].linear.x for c in self.pub.publish.call_args_list], [0.2, 0.0]
        )

    def test_publish_failure(self):
        self.pub.publish.side_effect = [RuntimeError(), None]
        with self.assertRaises(RuntimeError):
            execute(self.msg, self.pub, twist, self.stop, None, Mock())
        self.pub.publish.assert_called_with(twist())

    def test_disconnect(self):
        check = Mock(side_effect=[None, RuntimeError("disconnected")])
        self.msg.linear_x = 0.1
        with self.assertRaisesRegex(RuntimeError, "disconnected"):
            execute(self.msg, self.pub, twist, self.stop, None, check)
        self.assertEqual(self.pub.publish.call_count, 2)
        self.pub.publish.assert_called_with(twist())

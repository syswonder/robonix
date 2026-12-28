from __future__ import annotations

import os
import struct
import subprocess
import time
import unittest
from unittest.mock import MagicMock, call, patch

from lite3_quadruped.backends import create_backend
from lite3_quadruped.backends.hardware import COMMANDS, HEARTBEAT, HardwareBackend
from lite3_quadruped.backends.protocol import decode
from lite3_quadruped.backends.simulation import SimulationBackend
from lite3_quadruped.config import ConfigError, parse_config


def report(basic, gait=0, motion=0, policy=None, zeroed=False, error=0):
    length = 212 if policy is None else 220
    packet = bytearray(length)
    struct.pack_into("<IIIii", packet, 0, 2305, length - 12, 1, basic, gait)
    if policy is not None:
        struct.pack_into("<i", packet, 20, policy)
    struct.pack_into("<Ii", packet, length - 40, error, motion)
    packet[length - 19] = int(zeroed)
    return decode(packet, length)


class ConfigTests(unittest.TestCase):
    def test_hardware_is_backward_compatible_default(self):
        with patch.dict(os.environ, {}, clear=True):
            config = parse_config({})
        self.assertEqual(config.backend, "hardware")
        self.assertEqual(config.odom_topic, "/odom")

    def test_simulation_defaults_to_standard_odom(self):
        with patch.dict(os.environ, {}, clear=True):
            config = parse_config({"backend": "simulation"})
        self.assertEqual(config.backend, "simulation")
        self.assertEqual(config.odom_topic, "/odom")

    def test_simulation_rejects_every_hardware_network_key(self):
        for key in ("target_ip", "target_port", "local_port", "app_port"):
            with (
                self.subTest(key=key),
                patch.dict(os.environ, {}, clear=True),
                self.assertRaisesRegex(ConfigError, key),
            ):
                parse_config({"backend": "simulation", key: "unsafe"})

    def test_environment_can_select_backend(self):
        with patch.dict(os.environ, {"LITE3_BACKEND": "simulation"}, clear=True):
            config = parse_config({})
        self.assertEqual(config.backend, "simulation")


class BackendTests(unittest.TestCase):
    def simulation(self) -> SimulationBackend:
        config = parse_config(
            {
                "backend": "simulation",
                "sentinel_timeout_s": 1.0,
            }
        )
        backend = create_backend(config)
        self.assertIsInstance(backend, SimulationBackend)
        return backend

    @patch.object(SimulationBackend, "_trigger", return_value=(True, "accepted"))
    def test_simulation_postures_map_to_services(self, run):
        backend = self.simulation()
        expected = {
            "stand": "/lite3_sim/stand",
            "sit": "/lite3_sim/lie_down",
            "reset": "/lite3_sim/reset",
            "emergency_stop": "/lite3_sim/emergency_stop",
        }
        for posture, service in expected.items():
            with self.subTest(posture=posture):
                success, _ = backend.set_posture(posture)
                self.assertTrue(success)
                run.assert_called_with(service)

    @patch("lite3_quadruped.backends.simulation.subprocess.run")
    def test_simulation_discovery_checks_topic_type(self, run):
        run.return_value = subprocess.CompletedProcess(
            [], 0, "nav_msgs/msg/Odometry\n", ""
        )
        backend = self.simulation()
        topic = backend.required_topics()[1]
        self.assertTrue(backend.wait_for_topic(topic))
        self.assertEqual(run.call_args.args[0], ["ros2", "topic", "type", "/odom"])

    @patch("lite3_quadruped.backends.simulation.subprocess.run")
    def test_simulation_sentinel_reads_each_required_topic(self, run):
        run.return_value = subprocess.CompletedProcess([], 0, "message", "")
        backend = self.simulation()
        backend.verify_activity()
        topics = [call.args[0][4] for call in run.call_args_list]
        self.assertEqual(topics, ["/clock", "/odom", "/joint_states"])

    def test_hardware_keeps_manifest_network_values(self):
        config = parse_config(
            {
                "backend": "hardware",
                "target_ip": "192.0.2.10",
                "target_port": 1234,
            }
        )
        backend = create_backend(config)
        self.assertIsInstance(backend, HardwareBackend)
        self.assertEqual(backend.target_ip, "192.0.2.10")
        self.assertEqual(backend.target_port, 1234)

    def test_confirmation_requires_fresh_stationary_feedback(self):
        backend = self.hardware()
        with patch("time.monotonic") as clock:
            clock.return_value = 10.0
            backend._record_state(report(6))

            def tick(delay):
                clock.return_value += delay
                backend._record_state(report(6))
                return False

            with patch.object(backend.stop, "wait", side_effect=tick):
                self.assertTrue(backend.confirm_posture("stand")[0])
            self.assertGreaterEqual(clock.return_value, 10.5)
            clock.return_value += 0.3
            self.assertFalse(backend.confirm_posture("stand")[0])
            backend._record_state(report(1, error=1))
            self.assertFalse(backend.confirm_posture("sit")[0])

    def test_confirmation_timeout_does_not_dispatch(self):
        backend = self.hardware()
        with patch("time.monotonic") as clock, patch.object(backend, "_send_udp") as send:
            clock.return_value = 10.0
            backend._record_state(report(1))

            def tick(delay):
                clock.return_value += delay
                backend._record_state(report(1))
                return False

            with patch.object(backend.stop, "wait", side_effect=tick):
                self.assertFalse(backend.confirm_posture("stand")[0])
            self.assertGreaterEqual(clock.return_value, 25.0)
            send.assert_not_called()

    def hardware(self, **options):
        return create_backend(
            parse_config(
                {
                    "backend": "hardware",
                    "target_ip": "192.0.2.30",
                    "target_port": 4321,
                    **options,
                }
            )
        )

    def test_no_default_hardware_endpoint(self):
        with self.assertRaisesRegex(ValueError, "target_ip"):
            create_backend(parse_config({})).prepare()

    @patch("lite3_quadruped.backends.hardware.socket.socket")
    @patch("lite3_quadruped.backends.hardware.threading.Thread")
    def test_hardware_waits_for_own_state(self, thread, socket):
        backend = self.hardware()
        backend.prepare()
        socket.return_value.bind.assert_called_once_with(("", 43897))
        socket.return_value.settimeout.assert_called_once_with(0.1)
        with self.assertRaises(RuntimeError):
            backend.verify_activity()
        thread.return_value.is_alive.return_value = False
        backend.shutdown()
        socket.return_value.close.assert_called_once()

    @patch("lite3_quadruped.backends.hardware.time.sleep")
    @patch("lite3_quadruped.backends.hardware.threading.Thread")
    def test_hardware_activate_starts_heartbeat_and_sends_init(self, thread, sleep):
        backend = self.hardware()
        with (
            patch.object(backend, "verify_activity"),
            patch.object(backend, "_send_udp") as send,
        ):
            backend.activate()
        thread.return_value.start.assert_called_once_with()
        self.assertEqual(send.call_args_list, [call(HEARTBEAT), call(COMMANDS["init"])])
        sleep.assert_called_once_with(2.0)

    def with_pose(self, state):
        backend = self.hardware()
        backend.worker = MagicMock()
        backend._record_state(state)
        backend._record_state(state)
        return backend

    @patch("lite3_quadruped.backends.hardware.socket.socket")
    @patch("lite3_quadruped.backends.hardware.time.sleep")
    def test_hardware_posture_uses_configured_motion_host(self, sleep, socket):
        backend = self.with_pose(report(1))
        self.assertEqual(COMMANDS["stand"], COMMANDS["sit"])
        for target, basic in (("stand", 6), ("sit", 1)):
            ok, message = backend.set_posture(target)
            self.assertTrue(ok)
            self.assertIn("dispatched", message)
            sleep.assert_called_once_with(1.0)
            sleep.reset_mock()
            backend._record_state(report(basic))
            self.assertIn("already", backend.set_posture(target)[1])
            sleep.assert_not_called()
            socket.return_value.__enter__.return_value.sendto.assert_called_once_with(
                struct.pack("<III", *COMMANDS[target]), ("192.0.2.30", 4321)
            )
            socket.reset_mock()
        self.assertFalse(backend.set_posture("unsupported")[0])

    @patch("lite3_quadruped.backends.hardware.threading.Thread")
    def test_first_heartbeat_failure_prevents_init(self, thread):
        backend = self.with_pose(report(1))
        with patch.object(backend, "_send_udp", side_effect=OSError) as send:
            with self.assertRaises(OSError):
                backend.activate()
        send.assert_called_once_with(HEARTBEAT)
        thread.return_value.start.assert_not_called()

    @patch("lite3_quadruped.backends.hardware.time.sleep")
    def test_unknown_idle_feedback_allows_only_stand(self, sleep):
        for basic in (0, 42, 98):
            for policy in (None, 0):
                with self.subTest(basic=basic, policy=policy):
                    backend = self.with_pose(report(basic, policy=policy, zeroed=True))
                    with patch.object(backend, "_send_udp") as send:
                        self.assertFalse(backend.set_posture("sit")[0])
                        send.assert_not_called()
                        self.assertTrue(backend.set_posture("stand")[0])
                        send.assert_called_once_with(COMMANDS["stand"])
                        self.assertFalse(backend.state.can_move)
                        sleep.assert_called_once_with(1.0)
                        sleep.reset_mock()

    def test_velocity_pending_stop_blocks_posture(self):
        for basic in (1, 6, 42):
            backend = self.with_pose(report(basic))
            backend.last_velocity = time.monotonic() - backend.timeout
            with patch.object(backend, "_send_udp") as send:
                for target in ("stand", "sit"):
                    self.assertFalse(backend.set_posture(target)[0])
                send.assert_not_called()

    def test_only_known_stationary_reports_identify_posture(self):
        for basic in (0, 4, 5, 7, 8, 17, 98):
            self.assertEqual(report(basic).posture, "unknown")
        self.assertEqual(report(1, motion=11).posture, "unknown")
        self.assertEqual(report(6, motion=1).posture, "unknown")
        self.assertEqual(report(6, gait=12).posture, "unknown")
        for gait in (0, 2, 4, 5, 6, 13):
            self.assertEqual(report(6, gait=gait).posture, "stand")

    def test_same_target_uses_latest_report_without_transition_history(self):
        backend = self.hardware()
        backend.worker = MagicMock()
        with patch.object(backend, "_send_udp") as send:
            for basic, target in ((1, "sit"), (6, "stand"), (1, "sit")):
                backend._record_state(report(basic))
                ok, message = backend.set_posture(target)
                self.assertTrue(ok)
                self.assertIn("already", message)
            send.assert_not_called()

    def test_zero_flag_does_not_identify_posture(self):
        for policy in (None, 0):
            for basic, expected in ((98, "unknown"), (1, "sit"), (6, "stand")):
                for flag in (True, False):
                    state = report(basic, policy=policy, zeroed=flag)
                    self.assertEqual(state.zero_position_flag, flag)
                    self.assertEqual(state.posture, expected)

    def test_external_posture_change_and_freshness(self):
        backend = self.with_pose(report(6, 13))
        with patch.object(backend, "_send_udp") as send:
            self.assertTrue(backend.set_posture("stand")[0])
            backend._record_state(report(1))
            self.assertTrue(backend.set_posture("sit")[0])
            backend.last_state = time.monotonic() - 0.4
            self.assertFalse(backend.set_posture("sit")[0])
            send.assert_not_called()

    def test_unsafe_and_busy_states_never_toggle(self):
        for state in (
            report(1, 0, 11),
            report(42, motion=1),
            report(42, error=1),
            report(6, error=1),
            report(6, 0, 1),
            report(6, 0, 4),
            report(6, 99),
            report(16, 0, 1, 18),
            *(report(i) for i in (4, 5, 7, 8, 9, 11, 16, 17, 18, 20, 99)),
        ):
            backend = self.with_pose(state)
            with patch.object(backend, "_send_udp") as send:
                for target in ("stand", "sit"):
                    self.assertFalse(backend.set_posture(target)[0])
                send.assert_not_called()

    def test_closed_backend_never_toggles(self):
        backend = self.with_pose(report(1))
        backend.interrupt_posture()
        with patch.object(backend, "_send_udp") as send:
            self.assertFalse(backend.set_posture("stand")[0])
            send.assert_not_called()

    def test_stale_feedback_never_toggles(self):
        for basic in (1, 6, 98):
            backend = self.with_pose(report(basic))
            backend.last_state -= 0.4
            with patch.object(backend, "_send_udp") as send:
                for target in ("stand", "sit"):
                    self.assertFalse(backend.set_posture(target)[0])
                send.assert_not_called()

    def test_posture_interlock_and_zero_velocity(self):
        backend = self.with_pose(report(6, 2, 1))
        twist = MagicMock()
        twist.linear.x, twist.linear.y, twist.angular.z = 0.1, 0.0, 0.0
        with patch.object(backend, "_velocity") as velocity:
            backend.publish(twist)
            backend.last_velocity = time.monotonic()
            backend._record_state(report(7))
            backend._expire(time.monotonic())
            velocity.assert_called_with(0, 0, 0)
            with self.assertRaises(RuntimeError):
                backend.publish(twist)
            twist.linear.x = 0
            backend.publish(twist)
            self.assertEqual(velocity.call_count, 3)

    def test_ai_policy_interlock(self):
        for policy in (None, 0, 16, 18, 20, 99):
            state = report(16, 0, 1, policy)
            self.assertEqual(state.policy, policy)
            self.assertEqual(state.can_move, policy in (0, 20))

    def test_heartbeat_and_expiry(self):
        backend = self.hardware()
        backend.stop = MagicMock()
        backend.stop.is_set.side_effect = [False, True]
        backend.last_velocity = 1.0
        backend.last_state = 1.5
        with (
            patch.object(backend, "_send_udp") as send,
            patch.object(backend, "_velocity") as stop,
            patch("time.monotonic", side_effect=[1.30, 1.51]),
        ):
            backend._heartbeat_loop()
        send.assert_called_once_with(HEARTBEAT)
        stop.assert_called_once_with(0.0, 0.0, 0.0)

    def test_reject_unrelated_source_and_short_frames(self):
        backend = self.hardware()
        backend.receiver = MagicMock()
        backend.feedback = MagicMock()
        frames = [(bytes(212), ("192.0.2.31", 1)), (b"bad", ("192.0.2.30", 1))]

        def receive(_size):
            if len(frames) == 1:
                backend.stop.set()
            return frames.pop(0)

        backend.receiver.recvfrom.side_effect = receive
        backend._receive()
        backend.feedback.publish.assert_not_called()
        self.assertFalse(backend.ready.is_set())

    @patch.object(SimulationBackend, "_trigger", return_value=(False, "failed"))
    def test_no_simulation_stop_before_activation(self, run):
        backend = self.simulation()
        backend.shutdown()
        run.assert_not_called()
        backend.activate()
        with self.assertRaises(RuntimeError):
            backend.shutdown()

    def test_only_valid_host_state_unlocks_hardware(self):
        backend = self.hardware()
        backend.receiver = MagicMock()
        backend.feedback = MagicMock()
        packet = struct.pack("<III", 2305, 200, 1) + bytes(200)
        sources = iter(["192.0.2.31", backend.target_ip])

        def receive(_size):
            ip = next(sources)
            if ip == backend.target_ip:
                self.assertFalse(backend.ready.is_set())
                backend.stop.set()
            return packet, (ip, 1)

        backend.receiver.recvfrom.side_effect = receive
        backend._receive()
        self.assertTrue(backend.wait_ready())
        backend.feedback.publish.assert_called_once()

    @patch("lite3_quadruped.backends.hardware.socket.socket")
    def test_feedback_loss_stops_once_and_rejects_new_velocity(self, sock):
        backend = self.hardware()
        backend.worker = MagicMock()
        backend._record_state(report(6))
        backend.last_state = 3.0
        backend.timeout = 5.0
        twist = MagicMock()
        twist.linear.x, twist.linear.y, twist.angular.z = 0.2, 0.0, 0.1
        with patch("time.monotonic", return_value=3.1):
            backend.publish(twist)
        backend._expire(4.2)
        backend._expire(4.3)
        with patch("time.monotonic", return_value=4.4), self.assertRaises(RuntimeError):
            backend.publish(twist)
        calls = sock.return_value.__enter__.return_value.sendto.call_args_list
        self.assertEqual(len(calls), 6)
        self.assertEqual(
            [struct.unpack("<IIId", c.args[0])[-1] for c in calls],
            [0.2, 0.0, -0.1, 0.0, 0.0, 0.0],
        )

"""Regression: timeout cleanup must not destroy entities under dispatch."""
from concurrent.futures import Future
from types import SimpleNamespace
import threading
import unittest
from unittest.mock import Mock, patch
from mapping_rbnx import ros_runtime


class RuntimeTests(unittest.TestCase):
    def modules(self, node, executor):
        return patch.dict('sys.modules', {
            'rclpy.node': SimpleNamespace(Node=Mock(return_value=node)),
            'rclpy.executors': SimpleNamespace(SingleThreadedExecutor=Mock(return_value=executor)),
        })

    def test_service_exit_paths_close_only_after_dispatch_returns(self):
        for outcome in ['success', 'timeout', 'unavailable', 'error']:
            with self.subTest(outcome=outcome):
                node, executor, source = Mock(), Mock(), Mock()
                client = node.create_client.return_value
                client.wait_for_service.return_value = outcome != 'unavailable'
                future = Future()
                client.call_async.return_value = future
                events = []
                def spin(*args, **kwargs):
                    events.append('dispatch')
                    if outcome == 'success': future.set_result('parameters')
                    if outcome == 'error': raise RuntimeError('dispatch failed')
                    events.append('returned')
                executor.spin_until_future_complete.side_effect = spin
                executor.shutdown.side_effect = lambda: events.append('shutdown')
                node.destroy_node.side_effect = lambda: events.append('destroy')
                with self.modules(node, executor):
                    ok, result = ros_runtime.call_service(source, object, '/test', object(), .01)
                self.assertEqual(ok, outcome == 'success')
                self.assertEqual(events[-2:], ['shutdown', 'destroy'])
                if outcome in ['timeout', 'error']: self.assertTrue(future.cancelled())
                if outcome == 'success': self.assertEqual(result, 'parameters')
                if outcome == 'unavailable': executor.spin_until_future_complete.assert_not_called()

    def test_observer_joins_before_shutdown_or_entity_destruction(self):
        node, executor = Mock(), Mock()
        entered = threading.Event()
        released = threading.Event()
        def spin(**kwargs):
            entered.set()
            released.wait(1)
        executor.spin_once.side_effect = spin
        executor.wake.side_effect = released.set
        order = []
        with self.modules(node, executor):
            worker = ros_runtime.ObservationWorker(Mock(), lambda _: order.append('setup'),
                lambda: order.append('teardown'))
            self.assertTrue(entered.wait(1))
            def shutdown():
                self.assertFalse(worker.thread.is_alive())
                order.append('shutdown')
            executor.shutdown.side_effect = shutdown
            node.destroy_node.side_effect = lambda: order.append('destroy')
            worker.close(); worker.close()
        self.assertEqual(order, ['setup', 'shutdown', 'teardown', 'destroy'])

    def test_receiver_failure_is_visible_and_cleanup_remains_possible(self):
        node, executor = Mock(), Mock()
        executor.spin_once.side_effect = RuntimeError('lost executor')
        with self.modules(node, executor):
            worker = ros_runtime.ObservationWorker(Mock(), lambda _: None)
            worker.thread.join(timeout=1)
            with self.assertRaisesRegex(RuntimeError, 'lost executor'): worker.check()
            worker.close()
        node.destroy_node.assert_called_once()

    def test_unstopped_thread_keeps_entities_alive(self):
        node, executor = Mock(), Mock()
        with self.modules(node, executor), patch('mapping_rbnx.ros_runtime.threading.Thread') as thread:
            thread.return_value.is_alive.return_value = True
            worker = ros_runtime.ObservationWorker(Mock(), lambda _: None)
            with self.assertRaisesRegex(RuntimeError, 'entities retained'): worker.close()
        executor.shutdown.assert_not_called()
        node.destroy_node.assert_not_called()


class IncrementalCleanupTests(unittest.TestCase):
    def test_success_failure_and_cancellation_release_only_owned_observer(self):
        from mapping_rbnx import map_ops
        for completed in (True, False):
            with self.subTest(completed=completed):
                source, ops = Mock(), Mock()
                backend = map_ops._LocalizationBackend(source, ops, '/unused', 'base', target_mode='mapping')
                backend.engine_started = True
                backend.observation_worker = Mock()
                backend.reentry_grid = Mock()
                events = []
                backend.observation_worker.close.side_effect = lambda: events.append('observer_closed')
                backend.reentry_grid.cleanup.side_effect = lambda: events.append('grid_cleaned')
                with patch.object(map_ops.localizers, 'stop'), patch.object(map_ops, '_slam_session') as session, patch.object(map_ops.lifecycle, 'set_mode') as mode:
                    backend.cleanup(None, completed)
                    if completed:
                        ops.stop_engine.assert_not_called()
                        session.assert_not_called()
                        mode.assert_not_called()
                    else:
                        ops.stop_engine.assert_called_once()
                        session.return_value.suspend.assert_called_once()
                        mode.assert_called_once_with('localization')
                source.destroy_subscription.assert_not_called()
                self.assertEqual(events, ['observer_closed', 'grid_cleaned'])

    def test_dead_shared_executor_is_reported_without_silent_node_replacement(self):
        from mapping_rbnx import map_ops
        node = Mock()
        node._robonix_spin.is_alive.return_value = False
        with patch.object(map_ops, '_node', node):
            with self.assertRaisesRegex(RuntimeError, 'mapping ROS executor stopped'):
                map_ops._get_node()
            self.assertIs(map_ops._node, node)

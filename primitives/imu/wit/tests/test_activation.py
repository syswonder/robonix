# SPDX-License-Identifier: MulanPSL-2.0
from unittest.mock import Mock

from robonix_api import Err, Ok
from wit_imu import atlas_bridge as bridge


def test_missing_port_reports_reason_without_opening_ros(monkeypatch):
    monkeypatch.setattr(bridge, 'config', bridge.parse_config({'serial': {'port': '/nonexistent/test-imu'}}))
    result = bridge.activate_driver()
    assert isinstance(result, Err)
    assert '/nonexistent/test-imu' in result.message


def test_activation_starts_background_retry_without_waiting_for_samples(monkeypatch):
    thread = Mock()
    thread.is_alive.return_value = True
    constructor = Mock(return_value=thread)
    monkeypatch.setattr(bridge.threading, 'Thread', constructor)
    monkeypatch.setattr(bridge, 'retry_thread', None)
    monkeypatch.setattr(bridge, 'declared_topics', None)
    declare = Mock()
    monkeypatch.setattr(bridge.imu, 'declare_ros2_topic', declare)
    assert isinstance(bridge.activate(), Ok)
    assert declare.call_count == len(bridge.config['topics'])
    thread.start.assert_called_once()
    assert isinstance(bridge.activate(), Ok)
    constructor.assert_called_once()


def test_retry_logs_actual_missing_hardware_reason(monkeypatch, caplog):
    stopped = Mock()
    stopped.is_set.side_effect = [False, True]
    monkeypatch.setattr(bridge, 'stopping', stopped)
    monkeypatch.setattr(bridge, 'activate_driver', lambda: Err('IMU serial port is missing: /dev/test'))
    bridge.keep_connected()
    assert 'IMU serial port is missing: /dev/test' in caplog.text
    stopped.wait.assert_called_once_with(2)

"""IMU recording keeps receive time and the message timestamp together."""

import ast
import collections
import math
from pathlib import Path
from types import SimpleNamespace as S

import pytest

ROOT = Path(__file__).parents[1]


def methods(relative, class_name, names):
    source = ROOT / relative
    cls = next(
        node for node in ast.parse(source.read_text()).body
        if isinstance(node, ast.ClassDef) and node.name == class_name
    )
    picked = [
        node for node in cls.body
        if isinstance(node, ast.FunctionDef) and node.name in names
    ]
    assert {node.name for node in picked} == set(names)
    scope = {"math": math}
    exec(compile(ast.Module(body=picked, type_ignores=[]), str(source), "exec"), scope)
    return scope


def test_on_imu_records_receive_and_sensor_time():
    scope = methods("outdoor_nav/runtime.py", "OutdoorExecutor", ("on_imu",))
    scope["time"] = S(time=lambda: 123.5, monotonic=lambda: 45.0)
    msg = S(
        orientation=S(x=0.0, y=0.0, z=0.0, w=1.0),
        linear_acceleration=S(x=1.0, y=2.0, z=3.0),
        angular_velocity=S(x=0.1, y=0.2, z=0.3),
        header=S(stamp=S(sec=100, nanosec=250_000_000)),
    )
    node = S(recorder=S(active=True), imu_samples=[])
    scope["on_imu"](node, msg)
    sample = node.imu_samples[0]
    assert sample[0] == 123.5 and sample[1] == 45.0
    assert sample[2] == pytest.approx(100.25)
    assert sample[3:9] == (1.0, 2.0, 3.0, 0.1, 0.2, 0.3)
    assert sample[9:] == pytest.approx((0.0, 0.0, 0.0))


def test_record_tick_writes_sensor_stamp():
    scope = methods("outdoor_nav/runtime.py", "OutdoorExecutor", ("record_tick",))
    scope["time"] = S(monotonic=lambda: 10.0)
    written, states = [], []
    recorder = S(
        active=True,
        imu=lambda rows: written.extend(rows),
        scan=lambda rows: None,
        event=lambda *args, **kwargs: None,
        state=lambda **fields: states.append(fields),
    )
    zero = S(linear=S(x=0.0), angular=S(z=0.0))
    node = S(
        recorder=recorder,
        imu_samples=collections.deque([
            (1.0, 2.0, 100.25, 1.0, 2.0, 3.0, 0.1, 0.2, 0.3, 0.0, 0.0, 0.0)
        ]),
        scan_recorded_at=0.0,
        record={"scan_hz": 2.0},
        scan=None,
        scan_at=0.0,
        config={"sensor_timeout_s": 2.0},
        geo={},
        chassis={},
        guard={},
        owner=None,
        raw_command=zero,
        safe_command=zero,
        raw_received=0.0,
        safe_received=0.0,
        odom_twist=(0.0, 0.0),
        status=lambda *_: {"navigation_progress": {
            "action": "idle", "obstacle_state": "idle", "update_count": 0}},
        navigation_logged=None,
    )
    scope["record_tick"](node)
    assert written == [{
        "t": 1.0, "mono": 2.0, "stamp_s": 100.25,
        "a": [1.0, 2.0, 3.0], "g": [0.1, 0.2, 0.3], "rpy": [0.0, 0.0, 0.0],
    }]
    assert len(states) == 1

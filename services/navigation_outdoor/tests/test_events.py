"""Timeline events added to the recording: replan causes and gait waits."""
import ast
import math
from pathlib import Path
from types import SimpleNamespace as S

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


def grid(width=5, height=5, cost=0, fills=()):
    data = [cost] * (width * height)
    for row, col, value in fills:
        data[row * width + col] = value
    return S(
        info=S(width=width, height=height, resolution=1.,
               origin=S(position=S(x=0., y=0.), orientation=S())),
        data=data,
    )


def test_path_obstruction_reports_the_blocking_station_and_cost():
    scope = methods("outdoor_nav/executor.py", "Executor",
                    ("path_obstruction", "path_obstructed"))
    node = S(global_map=grid(fills=((1, 2, 100),)))
    node.path_obstruction = lambda points, position: scope["path_obstruction"](
        node, points, position)
    points = [{"x": 1., "y": 1.}, {"x": 2., "y": 1.}]
    hit = scope["path_obstruction"](node, points, {"x": 1., "y": 1.})
    assert hit == {"x": 2., "y": 1., "ahead_m": 1., "cost": 100}
    assert scope["path_obstructed"](node, points, {"x": 1., "y": 1.}) is True

    node.global_map = grid(fills=((1, 2, 69),))
    assert scope["path_obstruction"](node, points, {"x": 1., "y": 1.}) is None
    assert scope["path_obstructed"](node, points, {"x": 1., "y": 1.}) is False

    node.global_map = grid(width=1, height=1)
    assert scope["path_obstruction"](node, [{"x": 9., "y": 9.}], {"x": 0., "y": 0.}) is None
    assert scope["path_obstruction"](node, [], {"x": 0., "y": 0.}) is None
    node.global_map = None
    assert scope["path_obstruction"](node, points, {"x": 1., "y": 1.}) is None


def test_live_navigation_distinguishes_blocked_stale_stairs_and_idle():
    from outdoor_nav.core.guidance import RouteGuidance
    scope = methods('outdoor_nav/runtime.py', 'OutdoorExecutor', ('navigation_progress',))
    scope['TERMINAL'] = {'succeeded', 'failed', 'canceled'}
    progress = scope['navigation_progress']
    route = [{'x': 0., 'y': 0.}, {'x': 4., 'y': 0.}]
    guidance = RouteGuidance(route, route[0], route[-1])
    hit = {'x': 2., 'y': 0., 'ahead_m': 2., 'cost': 100}
    node = S(route_guidance=guidance,
             execution_progress=dict(path=route, waiting_since=5., updated_at=4.,
                                     update_count=2, update_reason='obstacle'),
             stairs_active=lambda: False, path_obstruction=lambda *args: hit)
    task = {'state': 'planning'}
    pose = {'x': 0., 'y': .2, 'yaw': math.pi/2}
    health = dict.fromkeys(('tf', 'localization', 'heading', 'lidar', 'global_map'), True)
    live = progress(node, 8., task, pose, health)
    assert live['action'] == 'waiting_path' and live['waiting_s'] == 3.
    assert live['obstacle_state'] == 'blocked' and live['obstruction'] == hit
    assert live['heading_error_rad'] < 0 and live['reference_deviation_m'] == .2
    assert live['update_count'] == 2 and live['update_age_s'] == 4.
    stale = progress(node, 8., task, pose, {**health, 'lidar': False})
    assert stale['obstacle_state'] == 'stale' and stale['obstruction'] is None
    lost = progress(node, 8., task, pose, {**health, 'localization': False})
    assert lost['next_waypoint'] is None and lost['heading_error_rad'] is None
    node.stairs_active = lambda: True
    assert progress(node, 8., task, pose, health)['obstacle_state'] == 'disabled'
    idle = progress(node, 8., None, pose, health)
    assert not idle['active'] and idle['action'] == 'idle'
    assert idle['waiting_s'] == 0 and idle['obstruction'] is None


class FakeRecorder:
    active = True

    def __init__(self):
        self.events = []

    def event(self, kind, **fields):
        self.events.append((kind, fields))


def test_recording_keeps_live_metrics_and_emits_only_navigation_changes():
    scope = methods('outdoor_nav/runtime.py', 'OutdoorExecutor', ('record_tick',))
    scope['time'] = S(monotonic=lambda: 8.)
    recorder, states = FakeRecorder(), []
    recorder.state = lambda **fields: states.append(fields)
    navigation = dict(action='waiting_path', obstacle_state='blocked', update_count=2,
                      waiting_s=3., heading_error_rad=.2, reference_deviation_m=.1)
    zero = S(linear=S(x=0.), angular=S(z=0.))
    node = S(recorder=recorder, imu_samples=[], scan_recorded_at=0., record={}, scan=None,
             geo={'imu_stream': {'yaw_deg': 12.}}, chassis={}, guard={}, owner=None,
             raw_command=zero, safe_command=zero, raw_received=0., safe_received=0., odom_twist=(0., 0.),
             status=lambda *args: {'navigation_progress': dict(navigation)})
    tick = scope['record_tick']
    tick(node)
    navigation['waiting_s'] = 4.
    tick(node)
    assert len(recorder.events) == 1 and recorder.events[0][0] == 'navigation'
    assert states[-1]['navigation']['waiting_s'] == 4.
    assert states[-1]['raw_imu_yaw_deg'] == 12.
    navigation['obstacle_state'] = 'stale'
    tick(node)
    assert len(recorder.events) == 2


def test_gait_timeline_records_request_wait_timeout_and_recovery():
    scope = methods("outdoor_nav/runtime.py", "OutdoorExecutor", ("log_gait",))
    log_gait = scope["log_gait"]
    recorder = FakeRecorder()
    node = S(recorder=recorder, gait_logged=None, gait_requested_at=None)
    position = {"x": 1., "y": 2., "yaw": .5}
    base = dict(target_gait='stairs', actual_gait='flat', route_progress_m=1.2,
                attempts=1, confirmed=False, failed=False,
                reason="stopping_before_gait_switch")

    log_gait(node, base, 1., position)
    log_gait(node, {**base, "reason": "waiting_for_eligible_state"}, 2., position)
    log_gait(node, {**base, "reason": "gait_switch_timeout", "failed": True}, 3., position)
    log_gait(node, {**base, "reason": None, "confirmed": True,
                    "actual_gait": 'stairs'}, 4., position)
    log_gait(node, {**base, "reason": None, "confirmed": True,
                    "actual_gait": 'stairs'}, 5., position)

    kinds = [kind for kind, _ in recorder.events]
    assert kinds == ["gait_request", "gait_wait", "gait_timeout", "gait_ready"]
    timeout = recorder.events[2][1]
    assert timeout["reason"] == "gait_switch_timeout" and timeout["waited_s"] == 2.
    assert timeout["target"] == 'stairs' and timeout["actual"] == 'flat'
    assert timeout["station_m"] == 1.2 and timeout["pose"] == {"x": 1., "y": 2., "yaw": .5}
    assert recorder.events[3][1]["waited_s"] == 3.
    assert node.gait_requested_at is None


def test_gait_timeline_is_silent_without_an_active_recording():
    scope = methods("outdoor_nav/runtime.py", "OutdoorExecutor", ("log_gait",))
    recorder = FakeRecorder()
    recorder.active = False
    node = S(recorder=recorder, gait_logged=None, gait_requested_at=None)
    scope["log_gait"](node, {"target_gait": 'stairs', "reason": "stopping_before_gait_switch"},
                      1., {"x": 0., "y": 0., "yaw": 0.})
    assert recorder.events == [] and node.gait_logged is None

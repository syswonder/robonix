from outdoor_nav.core.guidance import RouteGuidance
from outdoor_nav.core.tasks import ProgressBudget
from outdoor_nav.core.scan_health import healthy_scan
from types import SimpleNamespace as S
import math


def test_occupied_via_moves_only_to_known_free_space_within_one_meter():
    from outdoor_nav.core.guidance import free_via_point
    grid = S(info=S(width=40, height=40, resolution=.1,
                    origin=S(position=S(x=0., y=0.))), data=[100]*1600)
    point = {"x": 2.05, "y": 2.05}
    grid.data[20*40+27] = 0
    adjusted = free_via_point(point, grid)
    assert math.isclose(adjusted["x"], 2.75)
    assert math.isclose(adjusted["y"], 2.05)
    grid.data[20*40+27] = -1
    grid.data[20*40+35] = 0
    assert free_via_point(point, grid) == point


def test_ordered_u_route_and_bounded_horizon():
    a = {"x": 0.0, "y": 0.0}
    b = {"x": 0.0, "y": 0.1}
    g = RouteGuidance([a, {"x": 10.0, "y": 0.0}, {"x": 10.0, "y": 0.1}, b], a, b)
    assert (
        sum(
            math.dist(tuple(x.values()), tuple(y.values()))
            for x, y in zip(g.points, g.points[1:])
        )
        > 20
    )
    window = g.window(a)
    assert window[-1] < len(g.points) - 1
    assert math.dist(tuple(a.values()), tuple(g.points[window[-1]].values())) <= 6.0


def test_long_approach_keeps_short_horizon_and_entry_turn_without_expanding_route():
    import tracemalloc

    start, entry, goal = {"x": -10000000.0, "y": 0.0}, {"x": 0.0, "y": 0.0}, {"x": 0.0, "y": 20.0}
    tracemalloc.start()
    try:
        guidance = RouteGuidance([start, entry, goal], start, goal)
        assert guidance.remaining_length(start) == 10000020.0
        window = guidance.window(start)
        assert all(distance_from_start <= 6.0 for distance_from_start in (
            math.dist(tuple(start.values()), tuple(guidance.points[i].values())) for i in window))
        peak = tracemalloc.get_traced_memory()[1]
    finally:
        tracemalloc.stop()
    assert peak < 1024 * 1024
    entry_index = guidance.points.indices[1]
    guidance.index = entry_index - 1
    position = {"x": -2.0, "y": 0.0}
    assert guidance.remaining_length(position) == 22.0
    assert guidance.window(position)[0] == entry_index - 1
    assert guidance.points[entry_index] == entry
    assert entry_index in guidance.bends
    guidance.index = len(guidance.points) - 1
    assert guidance.final_leg and guidance.remaining_length(goal) == 0.0


def test_scan_inf_semantics_and_staleness():
    s = S(
        header=S(stamp=S(sec=1, nanosec=0), frame_id="base_link"),
        ranges=[math.inf],
        range_min=0.5,
        range_max=8.0,
        angle_increment=0.01,
    )
    assert healthy_scan(s, 1.1, 1.0)
    assert not healthy_scan(s, 2.1, 1.0)
    for ranges in ([], [math.nan], [-math.inf], [0.0]):
        s.ranges = ranges
        assert not healthy_scan(s, 1.1, 1.0)


def test_same_failure_and_progress_budgets():
    b = ProgressBudget(planner_patience_s=60.0, controller_patience_s=60.0)
    assert b.planned(False, 10.0) and b.planned(False, 69.0)
    assert not b.planned(False, 70.0)
    b.moved(0.0, 0.0, 100.0)
    for _ in range(20):
        assert b.controller_ended(120.0)
    assert not b.controller_ended(161.0)


def test_skip_evidence_requires_recent_known_occupied_nearby_cell():
    from outdoor_nav.core.guidance import observed_obstacle
    grid = S(header=S(frame_id='map', stamp=S(sec=10, nanosec=0)),
             info=S(width=10, height=10, resolution=1.,
                    origin=S(position=S(x=0., y=0.),
                             orientation=S(x=0., y=0., z=0., w=1.))), data=[0]*100)
    point, robot = {'x':2., 'y':2.}, {'x':0., 'y':0.}
    for value, expected in [(-1, False), (0, False), (70, False), (99, True), (100, True)]:
        grid.data[22] = value
        assert observed_obstacle(point, grid, robot, 10.1) is expected
    assert not observed_obstacle(point, grid, robot, 13.1)
    assert not observed_obstacle(point, grid, {'x':9., 'y':9.}, 10.1)


def planner_harness():
    # Execute the production async methods without importing ROS on this host.
    import ast
    from pathlib import Path
    from outdoor_nav.core.guidance import validate_point, free_via_point, observed_obstacle
    tree = ast.parse((Path(__file__).parents[1]/'outdoor_nav/executor.py').read_text())
    cls = next(n for n in tree.body if isinstance(n, ast.ClassDef) and n.name == 'Executor')
    methods = [n for n in cls.body if isinstance(n, ast.AsyncFunctionDef)
               and n.name in ('guided_path', 'plan_guided_window')]
    def pose(x=0., y=0.):
        return S(header=S(), pose=S(position=S(x=x, y=y), orientation=S(z=0., w=1.)))
    def goal():
        return S(goal=pose(), start=pose())
    from bisect import bisect_left
    from outdoor_nav.core.rolling_goal import candidates, path_within_window, stops_before_guide
    from outdoor_nav.core.ranger_planning import plan_segments
    scope = dict(plan_segments=plan_segments, bisect_left=bisect_left, rolling_candidates=candidates, stops_before_guide=stops_before_guide, path_within_window=path_within_window, Path=lambda:S(header=S(), poses=[]), validate_point=validate_point,
                 free_via_point=free_via_point, observed_obstacle=observed_obstacle,
                 ComputePathToPose=S(Goal=goal), GoalStatus=S(STATUS_SUCCEEDED=4),
                 healthy_scan=healthy_scan, math=math)
    exec(compile(ast.Module(body=methods, type_ignores=[]), '<production>', 'exec'), scope)
    return scope, pose


def test_progress_advances_at_the_adjusted_station():
    start, goal = {'x': 0., 'y': 0.}, {'x': 6., 'y': 0.}
    guidance = RouteGuidance([], start, goal)
    position = {'x': .25, 'y': 0.8}
    assert guidance.window(position)[0] == 1

    guidance.adjusted[1] = {'x': .5, 'y': 0.8}
    assert guidance.window(position)[0] == 2
    assert guidance.points[1] == {'x': .5, 'y': 0.}
    assert guidance.points[-1] == goal


def test_stair_path_ends_at_boundary_not_on_outgoing_leg():
    from outdoor_nav.core.guidance import RouteGuidance
    points = [dict(x=0., y=0.),dict(x=2., y=0.),dict(x=2., y=3.)]
    g = RouteGuidance(points,points[0],points[-1],checkpoints=[points[1]])
    assert g.points[g.window(points[0])[-1]] == points[1]
    assert g.window(points[1]) == (g.pending_boundary(),)


def test_station_passes_a_gait_boundary_after_a_wide_stair_exit():
    # Field case: the stairs gait cannot rotate, so the robot left the last
    # step 0.76 m off the line and could never get back; a 0.5 m band pinned
    # the station below the boundary and the schedule stayed in stairs forever.
    from outdoor_nav.core.gait import RouteStation
    reference = [{"x": 4.93, "y": 0.24}, {"x": 9.43, "y": 0.20}, {"x": 9.36, "y": 9.64}]
    station = RouteStation(reference, checkpoints=[{"x": 9.43, "y": 0.20}])
    boundary = station.offsets[1]
    assert station.update({"x": 9.0, "y": 0.25}) < boundary
    assert station.update({"x": 11.17, "y": 0.94}) > boundary


def test_station_uses_next_leg_without_hitting_the_boundary():
    from outdoor_nav.core.gait import RouteStation
    reference = [{"x": 4.93, "y": 0.24}, {"x": 9.43, "y": 0.20}, {"x": 9.36, "y": 9.64}]
    station = RouteStation(reference, checkpoints=[{"x": 9.43, "y": 0.20}])
    assert station.update({"x": 11.17, "y": 2.4}) > station.offsets[1]

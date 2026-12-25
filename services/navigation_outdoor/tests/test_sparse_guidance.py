import asyncio
from functools import partial
import math
from types import SimpleNamespace as S

import pytest

from outdoor_nav.core.guidance import RouteGuidance, projection
from outdoor_nav.core.rolling_goal import candidates
from test_guidance import planner_harness


def p(x, y=0.):
    return {'x':float(x), 'y':float(y)}


def grid(value=0, origin=(-10., -10.), yaw=0.):
    return S(header=S(frame_id='map', stamp=S(sec=10, nanosec=0)),
             info=S(width=100, height=100, resolution=.2,
                    origin=S(position=S(x=origin[0], y=origin[1]),
                             orientation=S(x=0., y=0., z=math.sin(yaw/2), w=math.cos(yaw/2)))),
             data=[value]*10000)


def run(guidance, position, costmap, fail=(), path_points=None, change=None, scan=None):
    scope, pose = planner_harness()
    calls = []
    if guidance.segmented:
        scope['rolling_candidates'] = lambda *a, **kw: pytest.fail("unexpected full-map search")

    def send(request):
        target = request.goal.pose.position
        calls.append((target.x, target.y))
        success = len(calls) not in fail
        start = request.start.pose.position
        poses = path_points or [(start.x, start.y), (target.x, target.y)]
        if change:
            change(n)
        result = S(status=4 if success else 6,
                   result=S(path=S(header=S(frame_id='map'), poses=[pose(*v) for v in poses] if success else [])))
        return S(accepted=True, get_result_async=lambda:result, cancel_goal_async=lambda:None)

    async def result(value, task):
        return value

    n = S(hardware=True, scan=scan, global_map=costmap, config={'sensor_timeout_s':1., 'footprint_radius_m':.5, 'planner_tolerance_m':.6},
          path_client=S(send_goal_async=send), result=result,
          get_clock=lambda:S(now=lambda:S(nanoseconds=10_100_000_000, to_msg=lambda:None)))
    n.plan_guided_window = partial(scope['plan_guided_window'], n)
    window = guidance.window(position, sparse=True)
    return asyncio.run(scope['guided_path'](n, guidance, window, position, 'task')), calls


def test_straight_road_uses_a_moving_lookahead_general_goal():
    g = RouteGuidance([p(0),p(4),p(12),p(80)], p(0), p(80))
    assert g.points.corners == [p(0),p(80)]
    first = g.window(p(0), sparse=True)
    assert len(first) == 1 and g.points[first[0]] == p(20)
    path, calls = run(g, p(0), grid())
    assert path is not None and len(calls) == 1 and 8.5 < calls[0][0] < 9.5 and not g.adjusted
    g = RouteGuidance([p(0),p(4),p(12),p(80)], p(0), p(80))
    target = g.window(p(4), sparse=True)
    assert g.points[target[0]] == p(24)
    assert g.points[g.index] != p(80) and not g.adjusted


def test_in_map_target_is_one_navfn_call():
    g = RouteGuidance([], p(0), p(6))
    path, calls = run(g, p(0), grid())
    assert path is not None and calls == [(6.,0.)]


def test_window_never_plans_beyond_boundary():
    a,b,c = p(0),p(4),p(4,4)
    g = RouteGuidance([a,b,c], a,c, checkpoints=[b])
    i = g.points.indices[1]
    path,calls = run(g,p(3.7),grid())
    assert g.index == i and calls == [(4.,0.)] and path is not None
    path,calls = run(g,p(3.7),grid(),fail=(1,))
    assert path is None and calls == [(4.,0.)] and not g.skipped
    assert g.window(p(4), sparse=True) == (i,)
    g.complete_boundary(i)
    assert g.window(p(4), sparse=True)[0] > i


def test_failed_ordinary_bend_tries_nearby_goals_not_the_next_leg():
    g = RouteGuidance([p(0),p(4),p(8,2)],p(0),p(8,2))
    path,calls = run(g,p(0),grid(),fail=(1,))
    assert path is not None and len(calls)==2
    assert 4. < calls[0][0] < 8.
    assert all(math.hypot(x-calls[0][0],y-calls[0][1])<=1. for x,y in calls)
    assert not g.skipped and g.index < g.points.indices[-1]


def test_path_crossing_boundary_then_returning_is_rejected():
    g = RouteGuidance([p(0),p(4),p(4,4)],p(0),p(4,4),checkpoints=[p(4)])
    path,calls = run(g,p(0),grid(),path_points=[(0,0),(4,1),(4,0)])
    assert path is None and calls == [(4.,0.)]


def test_blocked_proxy_candidates_are_inside_footprint_margin_and_reachable():
    m=grid()
    # A full-height wall separates the nearest edge from the robot.
    for y in range(100):m.data[y*100+75]=100
    choices=candidates(m,p(0),p(80),p(0),.5,10.1)
    assert choices and all(0 < point['x'] < 4.5 and temp for point,temp in choices)
    assert all(abs(point['y']) < 9.5 for point,_ in choices)


def test_blocked_optional_guide_chooses_side_or_ahead_safe_candidate():
    m=grid()
    for y in range(45,55):
        for x in range(65,75): m.data[y*100+x]=100
    choices=candidates(m,p(0),p(4),p(0),.5,10.1)
    assert choices and all(temporary is False for _,temporary in choices)
    assert all(math.hypot(v['x']-4.,v['y'])<=2.01 for v,_ in choices)
    assert all((v['x']-4.)*(4.)+(v['y'])*0. >= -1e-6 for v,_ in choices)
    # A required checkpoint still requests its exact point even when blocked.
    required=candidates(m,p(0),p(4),p(0),.5,10.1,required=True)
    assert required == [(p(4),False)]


def test_optional_target_behind_a_wall_falls_back_to_reachable_side():
    m=grid()
    for y in range(100):m.data[y*100+75]=100
    choices=candidates(m,p(0),p(6),p(0),.5,10.1)
    assert choices and choices[0][0]==p(6) and choices[0][1] is False
    assert any(point['x']<4.5 for point,_ in choices[1:])


def test_known_obstacle_at_edge_selects_another_safe_proxy():
    m=grid()
    for y in range(45,55):
        for x in range(90,100): m.data[y*100+x]=100
    choices=candidates(m,p(0),p(80),p(0),.5,10.1)
    assert choices
    assert choices[0][0]['x']>8.5 and abs(choices[0][0]['y'])>1.5


def test_unknown_is_allowed_only_when_planner_allows_it():
    m=grid(-1)
    assert candidates(m,p(0),p(80),p(0),.5,10.1)
    assert not candidates(m,p(0),p(80),p(0),.5,10.1,allow_unknown=False)


@pytest.mark.parametrize('kind',['absent','stale','frame','malformed','all_blocked'])
def test_bad_map_returns_no_path_without_straight_fallback(kind):
    m=grid()
    if kind=='absent':m=None
    if kind=='stale':m.header.stamp.sec=1
    if kind=='frame':m.header.frame_id='odom'
    if kind=='malformed':m.data=[]
    if kind=='all_blocked':m.data=[100]*10000
    g=RouteGuidance([],p(0),p(80))
    path,calls=run(g,p(0),m)
    assert path is None and not calls and not g.skipped


def test_all_navfn_failures_stop_after_bounded_candidates():
    g=RouteGuidance([],p(0),p(80))
    path,calls=run(g,p(0),grid(),fail=range(1,10))
    assert path is None and len(calls)==4 and not g.adjusted


def test_gradual_curve_preserves_shape_without_half_metre_targets():
    points=[p(30*math.sin(i*math.pi/40),30*(1-math.cos(i*math.pi/40))) for i in range(21)]
    g=RouteGuidance(points,points[0],points[-1])
    assert not g.boundary_headings
    assert len(g.points.corners)>2
    assert all(projection(v,g.points.corners)['distance_m']<=.05+1e-6 for v in points)
    first=g.window(points[0],sparse=True)[0]
    moved=g.window(points[3],sparse=True)[0]
    assert 0 < first < moved < len(g.points)
    assert 10. < math.dist(points[0].values(),g.points[first].values()) < 11.1
    assert max(projection(v, [points[0], g.points[first]])['distance_m']
               for v in g.points[:first]) <= .5


def test_u_route_does_not_jump_to_nearby_final_point():
    pts=[p(0),p(10),p(10,1),p(0,1)]
    g=RouteGuidance(pts,pts[0],pts[-1])
    w=g.window(p(0),sparse=True)
    assert g.points[w[0]]==p(10,.5)
    assert g.points[w[0]] != pts[-1]


def test_stair_dense_window_resumes_after_alignment():
    g=RouteGuidance([p(0),p(3),p(3,6)],p(0),p(3,6),checkpoints=[p(3)])
    assert len(g.window(p(0)))>1
    assert g.window(p(0),sparse=True)==(g.points.indices[1],)
    g.window(p(3))
    g.complete_boundary(g.pending_boundary())
    dense=g.window(p(3,1))
    assert len(dense)>1 and all(g.points[i]['x']==3. for i in dense)


def test_rotated_grid_uses_map_coordinates():
    m=grid(origin=(10.,-10.),yaw=math.pi/2)
    choices=candidates(m,p(0),p(80),p(0),.5,10.1)
    assert choices and 8.5<choices[0][0]['x']<9.5


def test_normal_map_publication_during_planning_does_not_starve_navigation():
    g=RouteGuidance([],p(0),p(6))
    path,_=run(g,p(0),grid(),change=lambda n:setattr(n,'global_map',grid()))
    assert path is not None


def test_rolling_origin_change_keeps_a_plan_still_inside_the_live_window():
    g=RouteGuidance([],p(0),p(6))
    path,calls=run(g,p(0),grid(),change=lambda n:setattr(n,'global_map',grid(origin=(-9.,-10.))))
    assert path is not None and len(calls)==1


def test_rolling_origin_change_rejects_a_plan_outside_the_live_window():
    g=RouteGuidance([],p(0),p(6))
    path,calls=run(g,p(0),grid(),change=lambda n:setattr(n,'global_map',grid(origin=(2.,-10.))))
    assert path is None and len(calls)==1


def test_costmap_size_change_during_planning_is_rejected():
    g=RouteGuidance([],p(0),p(6))
    def change(n):
        live=grid();live.info.width=50;live.data=[0]*5000;n.global_map=live
    path,calls=run(g,p(0),grid(),change=change)
    assert path is None and len(calls)==1


def test_stale_planning_snapshot_is_not_rescued_by_fresh_publication():
    g=RouteGuidance([],p(0),p(6))
    def change(n):
        fresh=grid();fresh.header.stamp.sec=14
        n.global_map=fresh
        n.get_clock=lambda:S(now=lambda:S(nanoseconds=14_100_000_000,to_msg=lambda:None))
    path,_=run(g,p(0),grid(),change=change)
    assert path is None


def test_moving_target_stops_at_next_gait_boundary_but_not_flat_bend():
    g=RouteGuidance([p(0),p(80),p(80,4)],p(0),p(80,4),checkpoints=[p(80)])
    i=g.points.indices[1]
    path,_=run(g,p(0),grid())
    assert path is not None and g.window(p(0),sparse=True)[0] < i
    assert g.window(p(9),sparse=True)[0] < i
    assert g.window(p(74),sparse=True)==(i,)
    assert not g.adjusted and not g.skipped
    turn=RouteGuidance([p(0),p(40),p(40,4)],p(0),p(40,4))
    j=turn.points.indices[1]
    assert turn.window(p(0),sparse=True)[0] < j
    assert turn.window(p(35),sparse=True)[0] > j


def test_lookahead_uses_along_road_projection_and_respects_short_boundaries():
    g = RouteGuidance([], p(0), p(80))
    assert g.points[g.window(p(3, 1.2), sparse=True)[0]] == p(23)
    assert g.next_waypoint(p(3, 1.2))["x"] == 23
    g = RouteGuidance([], p(0), p(1))
    assert g.points[g.window(p(0), sparse=True)[0]] == p(1)
    g = RouteGuidance([p(0), p(1), p(9)], p(0), p(9), checkpoints=[p(1)])
    assert g.points[g.window(p(0), sparse=True)[0]] == p(1)


def test_cut_budget_shortens_goal_on_s_curve_and_does_not_cancel_opposite_bends():
    points = [p(0), p(4, 1), p(8), p(12, -1), p(16), p(30)]
    def target(budget):
        g = RouteGuidance(points, points[0], points[-1], cut_tolerance_m=budget)
        return g.points[g.window(points[0], sparse=True)[0]]["x"]
    assert 4 <= target(.25) < target(.5) < 8 < target(1.5)


@pytest.mark.parametrize("minimum,expected_y", [(.5, .5), (2., 1.), (2.2, 1.5), (3., 2.)])
def test_minimum_lookahead_precedes_cut_budget_on_right_angle(minimum, expected_y):
    points = [p(0), p(1), p(1, 5)]
    g = RouteGuidance(points, points[0], points[-1], lookahead_min_m=minimum,
                      cut_tolerance_m=.5)
    assert g.points[g.window(p(0), sparse=True)[0]] == p(1, expected_y)


def test_short_boundary_caps_preview_even_when_cut_budget_already_exceeded():
    points = [p(0), p(1), p(1, 1), p(1, 5)]
    g = RouteGuidance(points, points[0], points[-1], checkpoints=[points[2]],
                      lookahead_min_m=3., cut_tolerance_m=.1)
    assert g.points[g.window(p(0), sparse=True)[0]] == points[2]


def test_dynamic_goal_does_not_pass_stairs_on_obstacle_detour():
    g = RouteGuidance([p(0), p(7), p(12)], p(0), p(12), checkpoints=[p(7)], lookahead_max_m=6.)
    path, _ = run(g, p(0), grid(), path_points=[(0,0), (7.5,0), (6,0)])
    assert path is None

def test_outside_window_target_uses_route_station_ahead_not_reverse_tip():
    # The last 0.28 m of the route hooks back; it must not define the forward direction.
    points = [p(0), p(0, 12), p(.6, 12.4), p(.4, 12.2)]
    g = RouteGuidance(points, points[0], points[-1], lookahead_max_m=100, cut_tolerance_m=100)
    assert g.points[g.window(p(0), sparse=True)[0]] == points[-1]
    path, calls = run(g, p(0), grid())
    assert path is not None and len(calls) == 1
    assert calls[0][0] == 0. and 8.5 < calls[0][1] < 9.5


def test_tiny_reverse_tip_at_target_does_not_reject_straight_approach():
    points = [p(0), p(0, 9), p(.6, 9.4), p(.4, 9.2)]
    g = RouteGuidance(points, points[0], points[-1], lookahead_max_m=100, cut_tolerance_m=100)
    path, calls = run(g, p(0, 1), grid())
    assert path is not None and calls == [(.4, 9.2)]


def test_long_reverse_final_segment_does_not_reject_straight_approach():
    # The last 2 m of the route goes backwards; route progress, not a local
    # direction vector, must decide whether the straight path is before the goal.
    points = [p(0), p(.5, 10), p(.5, 8)]
    g = RouteGuidance(points, points[0], points[-1], lookahead_max_m=100, cut_tolerance_m=100)
    path, calls = run(g, p(0), grid())
    assert path is not None and calls == [(.5, 8)]

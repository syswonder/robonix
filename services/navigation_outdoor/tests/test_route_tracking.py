from types import SimpleNamespace as S

import pytest

from outdoor_nav.core.gait import GaitSchedule, FLAT, STAIRS
from outdoor_nav.core.guidance import RouteGuidance
from outdoor_nav.core.straighten import straighten


def p(x,y): return dict(x=x,y=y)


def test_relocation_needs_separate_fresh_fixes_and_rearms_boundary():
    path = [p(0,0),p(10,0),p(10,10)]
    intervals = [dict(start_m=0,end_m=10,gait='flat'),
                 dict(start_m=10,end_m=20,gait='stairs')]
    g = RouteGuidance(path,path[0],path[-1],checkpoints=[path[1]])
    schedule = GaitSchedule(path,intervals,max_speed=.4)
    def tick(x,y,t,actual=STAIRS,stamp=None):
        return schedule.tick(dict(x=x,y=y,stamp_s=t if stamp is None else stamp), t,
                             actual,0,True,stopped=True)
    assert tick(10,6,1)[1]['motion_allowed']
    g.sync_route(schedule.route)
    assert g.pending_boundary() is None
    # A single bad fix never commands a gait; its repeat is not a confirmation.
    assert tick(3,0,2)[0] is None and not schedule.route.ready
    assert tick(3,0,4,stamp=2)[0] is None and not schedule.route.ready
    assert tick(10,6,5)[1]['motion_allowed'] and schedule.route.revision == 0
    assert tick(3,0,6)[0] is None
    assert tick(3,0,7.1)[0] == FLAT and schedule.route.revision == 1
    assert not tick(3,0,7.2)[1]['motion_allowed']
    g.sync_route(schedule.route)
    assert g.pending_boundary() is not None and g.index < g.pending_boundary()
    assert tick(3,0,7.3,FLAT)[1]['motion_allowed']


def test_flat_path_straightening_keeps_endpoints_and_checks_swept_body():
    def path():
        return [S(pose=S(position=S(x=x,y=y),orientation=S(x=0.,y=0.,z=0.,w=1.)))
                for x,y in [(1.,1.),(1.3,1.03),(1.6,.98),(1.9,1.)]]
    m = S(width=40,height=40,resolution=.1,origin=S(position=S(x=0.,y=0.),
          orientation=S(x=0.,y=0.,z=0.,w=1.)))
    grid = S(info=m,header=S(frame_id='map',stamp=S(sec=10,nanosec=0)),data=[0]*1600)
    poses=path(); straighten(poses,grid,.3,10.1,1.)
    assert [a.pose.position.y for a in poses] == [1.]*4
    assert poses[0].pose.position.x==1. and poses[-1].pose.position.x==1.9
    for cost in [-1,80,100]:
        grid.data[12*40+14]=cost  # off the centreline, under the footprint
        poses=path(); straighten(poses,grid,.3,10.1,1.)
        assert poses[1].pose.position.y==1.03
    grid.data[12*40+14]=0
    poses=path(); straighten(poses,grid,.3,15.,1.)
    assert poses[1].pose.position.y==1.03


def test_straightening_keeps_right_angle():
    from geometry_msgs.msg import PoseStamped
    from nav_msgs.msg import OccupancyGrid
    grid=OccupancyGrid();grid.header.frame_id='map';grid.info.width=grid.info.height=40
    grid.info.resolution=.1;grid.info.origin.orientation.w=1.;grid.data=[0]*1600
    points=[(1.,1.),(1.5,1.),(1.5,1.5)];poses=[]
    for x,y in points:
        pt=PoseStamped();pt.pose.position.x=x;pt.pose.position.y=y;poses.append(pt)
    straighten(poses,grid,.3,0.,1.)
    assert [(pt.pose.position.x,pt.pose.position.y) for pt in poses] == points


def test_relocation_to_crossing_does_not_commit_ambiguous_branch():
    path = [p(0,0),p(8,0),p(8,8),p(4,8),p(4,-2)]
    from outdoor_nav.core.gait import RouteStation
    route=RouteStation(path,max_speed=.4)
    route.update(p(8,6),0.)
    for t in (.2,.8,1.5,2.):
        route.update(p(4,0),t)
        assert not route.ready and route.revision==0
    route.update(p(8,6),2.1)
    assert route.ready and route.index==1


def test_stair_exit_passes_even_with_no_sample_on_boundary():
    path=[p(4.93,.24),p(9.43,.20),p(9.36,9.64)]
    from outdoor_nav.core.gait import RouteStation
    route=RouteStation(path); boundary=route.offsets[1]
    route.update(p(8.5,.55))
    assert route.update(p(9.04,.62)) < boundary
    assert route.update(p(9.46,.71)) >= boundary


def test_relocation_releases_controller_before_accepting_new_position():
    import asyncio
    from unittest.mock import AsyncMock, Mock, patch
    from outdoor_nav.runtime import OutdoorExecutor
    from outdoor_nav.executor import Executor
    n=object.__new__(OutdoorExecutor)
    n.synchronize_localization=AsyncMock(return_value=False); n.stopping=False
    n.gait_tick=Mock(); n.gait_schedule=S(route=S(revision=2)); n.handled_route_revision=1
    n.active_controller='FollowPath'; n.command_pub=Mock(); n.active_follow_requests=['old']; n.active_follow_results={}
    n.release_controller=AsyncMock(return_value=True); n.confirm_stop=AsyncMock(return_value=True)
    n.tasks=S(snapshot=Mock(return_value={'intervals':[{}],'gait_status':{'motion_allowed':True}}))
    with patch.object(Executor,'wait_for_ready_pose',new=AsyncMock(return_value=p(1,0))):
        assert asyncio.run(n.wait_for_ready_pose('task'))==p(1,0)
    n.release_controller.assert_awaited_once_with(['old'],{}); n.confirm_stop.assert_awaited_once()
    assert n.handled_route_revision==2 and n.active_controller is None


def test_short_retreat_moves_the_preview_back_without_a_gait_reset():
    route = [p(0, 0), p(40, 0)]
    g = RouteGuidance(route, *route)
    schedule = GaitSchedule(route, [dict(start_m=0, end_m=40, gait='flat')])
    targets, indices = [], []
    for x in (4., 3.5, 3., 3.5):
        here = p(x, 0)
        schedule.route.update(here)
        g.sync_route(schedule.route)
        i, = g.window(here, sparse=True)
        targets.append(g.points[i]['x'])
        indices.append(g.index)
    assert indices[0] > indices[1] > indices[2] < indices[3]
    assert targets == [24., 23.5, 23., 23.5]
    assert schedule.route.revision == 0


def test_confirmed_return_from_parallel_road_reopens_gait_and_preview():
    points = [p(0, 0), p(30, 0), p(30, 3), p(0, 3)]
    intervals = [dict(start_m=0, end_m=30, gait='flat'),
                 dict(start_m=30, end_m=33, gait='stairs'),
                 dict(start_m=33, end_m=63, gait='flat')]
    schedule = GaitSchedule(points, intervals, max_speed=1.)
    g = RouteGuidance(points, points[0], points[-1], checkpoints=points[1:3])
    def update(x, y, t):
        here = dict(x=x, y=y, stamp_s=t)
        schedule.tick(here, t, FLAT, 0., True, stopped=True, guidance=g)
        if schedule.route.ready:
            g.sync_route(schedule.route)
            i, = g.window(here, sparse=True)
            return g.points[i]
    assert update(20, 0, 0) == points[1]
    assert update(3, 3, 1) is None
    assert update(3, 3, 2.1) == points[-1]
    assert g.pending_boundary() is None
    assert update(21, 0, 3) is None
    assert update(21, 0, 4.1) == points[1]
    assert schedule.route.station == 21 and g.pending_boundary() == g.points.indices[1]

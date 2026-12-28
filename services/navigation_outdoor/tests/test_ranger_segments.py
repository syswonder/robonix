"""Ranger uses the existing six-metre window without searching the full map."""
from types import SimpleNamespace as S

from outdoor_nav.core.guidance import RouteGuidance
from test_sparse_guidance import grid, p, run


def test_remote_route_progress_across_original_grid_boundary():
    g = RouteGuidance([], p(0), p(240), segmented=True)
    assert len(g.points) == 61
    m = grid()
    m.info.width = m.info.height = 2000
    m.info.resolution = .1
    m.info.origin.position.y = -100.
    m.data = bytearray(4_000_000)
    for x in range(0, 240, 2):
        m.info.origin.position.x = x-100.
        path, calls = run(g, p(x), m)
        expected = range(4*(x//4+1), min(x+6, 240)+1, 4)
        assert [(round(px, 6), py) for px, py in calls] == [(v, 0.) for v in expected]
        assert path.poses[-1].pose.position.x == calls[-1][0]
        assert g.final_leg == (x >= 236)


def test_continuous_bends_are_joined_up_to_the_required_boundary():
    route = [p(0), p(1,.3), p(2), p(3,.3), p(3,4)]
    g = RouteGuidance(route, route[0], route[-1], checkpoints=[route[3]], segmented=True)
    path, calls = run(g, p(0), grid())
    assert calls == [(1., .3), (2., 0.), (3., .3)]
    assert len(path.poses) == 4
    assert g.pending_boundary() == 3
    path, _ = run(g, p(0), grid(), fail=(3,))
    assert path is None and not g.skipped


def test_origin_can_roll_but_route_must_still_fit_the_live_map():
    g = RouteGuidance([], p(0), p(40), segmented=True)
    def shift(x):
        return lambda n: setattr(n, 'global_map', grid(origin=(x,-10.)))
    assert run(g, p(0), grid(), change=shift(-9.8))[0]
    assert run(g, p(0), grid(), change=shift(-17.))[0] is None
    m = grid()
    m.header.stamp.sec -= 3
    assert run(g, p(0), m) == (None, [])
    assert run(g, p(0), grid(origin=(-17.,-10.))) == (None, [])
    assert run(g, p(0), grid())[1] == [(4., 0.)]


def test_new_map_cannot_make_a_stale_plan_fresh():
    g = RouteGuidance([], p(0), p(40), segmented=True)

    def slow_action(n):
        n.get_clock = lambda: S(now=lambda: S(nanoseconds=13_100_000_000))
        n.global_map = grid()
        n.global_map.header.stamp.sec = 13

    assert run(g, p(0), grid(), change=slow_action)[0] is None
    assert not g.adjusted and not g.skipped


def test_occupied_via_moves_locally_but_destination_does_not():
    m = grid()
    m.data[50*100+70] = 100
    g = RouteGuidance([], p(0), p(40), segmented=True)
    path, calls = run(g, p(0), m)
    assert path and calls[0] != (4., 0.) and 1 in g.adjusted
    g = RouteGuidance([], p(0), p(4), segmented=True)
    assert run(g, p(0), m, fail=(1,)) == (None, [(4., 0.)])


def test_skip_needs_lidar_evidence_and_a_successful_detour():
    m = grid()
    for row in range(44, 57):
        m.data[row*100+64:row*100+77] = [100]*13
    g = RouteGuidance([], p(0), p(40), segmented=True)
    pos = dict(p(2), yaw=0.)
    scan = S(header=S(frame_id='base_link', stamp=m.header.stamp), range_min=.1, range_max=8.,
             angle_min=0., angle_increment=.01, ranges=[2.])
    assert run(g, pos, m, fail=(1,))[0] is None and not g.skipped
    assert run(g, pos, m, fail=(1,2), scan=scan)[0] is None and not g.skipped
    path, calls = run(g, pos, m, fail=(1,), scan=scan)
    assert path and calls == [(4., 0.), (8., 0.)] and g.skipped == {1}

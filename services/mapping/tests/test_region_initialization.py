from types import SimpleNamespace as NS
from unittest.mock import patch
from mapping_rbnx import localizers, map_ops
from mapping_rbnx.slam_regions import excluded_ray


def test_working_grid_visible_without_checkpoint_parent():
    baseline = object()
    for mode, expected in [('localization', baseline), ('mapping', None)]:
        with patch.object(map_ops, '_SLAM_REENTRY', {'mode':'mapping', 'baseline':baseline}), patch.object(map_ops.lifecycle, 'current', return_value={'mode':mode}):
            assert map_ops.checkpoint_restore_preview_grid() is expected


def test_cleared_rays_do_not_dilute_retained_evidence():
    grid = NS(occupied_near=lambda x,y,t: x < 0, is_known=lambda x,y: True)
    scan = NS(angle_min=0., angle_increment=0., range_min=.01, range_max=10., ranges=[1.]*40+[3.]*60)
    pose=(-2.,0.,0.)
    grid.excluded_ray=excluded_ray({'bounds':[0.,-1.,2.,1.], 'margin_m':.05})
    fit,detail=localizers.scan_fit_of(grid,scan,pose)
    assert fit == 1., detail
    grid.occupied_near=lambda x,y,t: False
    assert localizers.scan_fit_of(grid,scan,pose)[0] == 0.
    scan.ranges=[1.]*2+[3.]*98
    assert localizers.scan_fit_of(grid,scan,pose)[0] == -1.


def test_crossing_rays():
    mask=excluded_ray({'bounds':[0.,0.,2.,2.], 'margin_m':.05})
    assert mask(-1.,1.,3.,1.)
    assert not mask(-1.,-1.,3.,-1.)


def test_rectangle_margin_includes_square_corners():
    manifest = {'bounds':[0.,0.,2.,2.], 'margin_m':.1}
    mask = excluded_ray(manifest)
    assert mask(-.09, -.09, -.5, -.09)
    assert not mask(-.11, -.11, -.5, -.11)
    # An explicitly supplied polygon uses a metric margin, like native hits().
    manifest['polygon'] = [[0.,0.],[2.,0.],[2.,2.],[0.,2.]]
    assert not excluded_ray(manifest)(-.09, -.09, -.5, -.09)

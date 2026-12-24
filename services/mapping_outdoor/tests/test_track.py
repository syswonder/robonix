# SPDX-License-Identifier: MulanPSL-2.0
"""Core geometry checks for the selected weighted-smoothing pipeline."""
from outdoor_mapping.network import build
from outdoor_mapping.track import distance, filter_track, resample, simplify, smooth


def samples(coordinates):
    return [dict(x=x, y=y, time_s=i*.2, utc=str(i*.2), index=i,
                 segment=0, quality=4, grade='fixed', gait_code=4097, gait='flat',
                 reference_point='base_link', origin_wgs84={'latitude':30.,'longitude':120.})
            for i,(x,y) in enumerate(coordinates)]


def test_geometry_does_not_depend_on_delivery_speed_or_duplicate_times():
    coordinates = [(i*.1, .01*(-1)**i) for i in range(41)]
    regular = samples(coordinates)
    burst = [dict(p, time_s=0., utc='0') for p in regular]
    expected = build(regular, 'same')['network']
    assert build(burst, 'same')['network'] == expected
    assert len(expected['roads']) == 1


def test_geometry_rejects_isolated_excursion_but_keeps_persistent_displacement():
    raw = samples([(i*.1, 0.) for i in range(21)])
    raw[10]['y'] = 5.
    chunks, report = filter_track(raw)
    assert [p['index'] for p in report['rejected']] == [10]
    assert len(chunks) == 1
    moved = samples([(i*.1, 0. if i<10 else 5.) for i in range(21)])
    chunks, report = filter_track(moved)
    assert not report['rejected'] and not report['gaps']


def test_only_acquisition_outages_split_batched_localization():
    raw = samples([(i*.1, 0.) for i in range(41)])
    for i,p in enumerate(raw):
        p.update(pose_stamp_s=i*.1, time_s=i*.1+(5. if i>=20 else 0.))
    chunks, report = filter_track(raw)
    assert len(chunks) == 1 and not report['gaps']
    for p in raw[20:]:p['pose_stamp_s'] += 3.
    chunks, report = filter_track(raw)
    assert len(chunks) == 2 and len(report['gaps']) == 1
    assert report['gaps'][0]['duration_s'] > 3.


def test_smoothing_reduces_noise_without_cutting_right_angle():
    raw=samples([(i*.1,.01*(-1)**i) for i in range(41)])
    fitted=smooth(raw)
    assert sum(p['y']**2 for p in fitted[2:-2]) < sum(p['y']**2 for p in raw[2:-2])*.1
    corner=samples([(i*.1,0.) for i in range(21)]+[(2.,i*.1) for i in range(1,21)])
    fitted=simplify(resample(smooth(corner)))
    assert any(distance(p,corner[20])<1e-9 for p in fitted)


def test_gait_boundary_and_acquisition_gap_are_preserved():
    raw=samples([(i*.1,0.) for i in range(41)])
    for p in raw[20:]:
        p.update(gait_code=4099,gait='stairs')
    roads=build(raw,'boundary')['network']['roads']
    assert len(roads)==2 and roads[0]['to']==roads[1]['from']
    assert roads[0]['gait']=='flat' and roads[1]['gait']=='stairs'
    for p in raw[20:]:
        p['segment']=1
    roads=build(raw,'gap')['network']['roads']
    assert len(roads)==2 and roads[0]['to']!=roads[1]['from']


def test_collapsed_stop_at_gait_boundary_keeps_route_connected():
    from outdoor_mapping.routing import plan_route
    raw=samples([(i*.1,0.) for i in range(21)]
                + [(2.+i*.008,0.) for i in range(1,76)]
                + [(2.6+i*.1,0.) for i in range(1,21)])
    for p in raw[21:]:
        p.update(gait_code=4099,gait='stairs')
    network=build(raw,'stop-boundary')['network']
    a,b=network['roads']
    assert a['to']==b['from']
    assert a['points'][-1]==b['points'][0]
    for start,goal in [(a['points'][0],b['points'][-1]),(b['points'][-1],a['points'][0])]:
        assert plan_route(network,start,goal)['length_m']>4.


def test_short_gait_changes_at_rest_do_not_break_shared_junction():
    raw=samples([(i*.1,0.) for i in range(21)] + [(2.,0.)]*31
                + [(2.+i*.1,0.) for i in range(1,21)])
    for p in raw[21:24]:p.update(gait_code=4099,gait='stairs')
    for p in raw[24:50]:p.update(gait_code=61444,gait='unknown')
    network=build(raw,'idle-gaits')['network']
    from outdoor_mapping.routing import plan_route
    assert plan_route(network,{'x':0.,'y':0.},{'x':4.,'y':0.})['length_m']==4.

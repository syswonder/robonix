"""Runtime confidence must use independent synchronized current evidence."""
import collections,concurrent.futures,threading,math
from types import SimpleNamespace as NS
from unittest.mock import Mock,patch
import pytest
from mapping_rbnx.trust_monitor import TrustMonitor
from mapping_rbnx import webui,map_ops

CONTEXT=('lab',3,7)
def observations(n,values=(.3,.35,.4)):
    return [dict(key=('laser',n*100+i),fit=v,source_stamp=n+i*.01) for i,v in enumerate(values)]

def low_monitor():
    m=TrustMonitor()
    for n in range(7):r=m.observe(CONTEXT,n*2.,observations(n))
    return m,r

def test_current_recovery_does_not_wait_for_old_display_median():
    m=TrustMonitor()
    for n in range(6):m.observe(CONTEXT,n*2.,observations(n))
    r=m.observe(CONTEXT,12.,observations(7,(.72,.74,.8)))
    assert r['verdict']=='ok' and r['fit']==.74 and r['smoothed_fit']<.6
    assert r['bad_for_s']==0 and not r['recovery_due']

def test_sustained_independent_bad_scans_still_trigger_and_claim_once():
    m,r=low_monitor()
    assert r['recovery_due'] and r['bad_for_s']==12
    assert m.claim(CONTEXT,r['seq'])
    assert not m.claim(CONTEXT,r['seq'])
    m.finish(CONTEXT,True,12.)
    assert not m.claim(CONTEXT,r['seq'])

def test_repeated_cached_scan_is_not_multiple_witnesses():
    m=TrustMonitor()
    for n in range(8):r=m.observe(CONTEXT,n*2.,observations(1),pending=True)
    assert r['kind']=='pending' and not r['recovery_due']

def test_mixed_or_unscored_observations_are_not_a_false_conviction():
    m=TrustMonitor()
    for n in range(8):
        r=m.observe(CONTEXT,n*2.,observations(n,(.2,.9,-1.)))
        assert r['kind']=='unknown' and not r['recovery_due']
    assert m.bad_since is None

def test_one_outlier_does_not_defeat_two_consistent_frames():
    m=TrustMonitor()
    assert m.observe(CONTEXT,0.,observations(1,(.9,.2,.3)))['kind']=='bad'
    assert m.observe(CONTEXT,2.,observations(2,(.1,.8,.9)))['kind']=='good'

def test_lost_synchronized_inputs_are_still_protected():
    m=TrustMonitor()
    for t in range(0,14,2):r=m.observe(CONTEXT,float(t),[],reason='Historical TF unavailable')
    assert r['verdict']=='stale' and r['recovery_due']

def test_context_reset_and_sampling_gap_break_continuity():
    m,r=low_monitor()
    r=m.observe(('other',4,8),14.,observations(8))
    assert not r['recovery_due'] and r['bad_for_s']==0
    r=m.observe(('other',4,8),30.,observations(9))
    assert not r['recovery_due'] and r['bad_for_s']==0

def test_newer_good_evidence_invalidates_unclaimed_old_action():
    m,r=low_monitor();m.observe(CONTEXT,14.,observations(8,(.8,.9,.95)))
    assert not m.claim(CONTEXT,r['seq'])

def test_failed_restart_is_not_reported_as_withdrawal_and_has_retry_backoff():
    m,r=low_monitor();assert m.claim(CONTEXT,r['seq']);m.finish(CONTEXT,False,12.)
    assert not m.result['withdrawn']
    assert not m.observe(CONTEXT,14.,observations(8))['recovery_due']
    assert m.observe(CONTEXT,24.,[],reason='TF unavailable')['recovery_due']

def ready_patch(m,gen=3,phase='ready'):
    from contextlib import ExitStack
    stack=ExitStack()
    stack.enter_context(patch.object(webui,'_slam_trust',m))
    stack.enter_context(patch.object(map_ops.lifecycle,'current',return_value={'map_id':'lab','generation':gen,'mode':'localization'}))
    stack.enter_context(patch.object(map_ops._LOCALIZATION,'snapshot',return_value={'map_id':'lab','generation':gen,'run_id':7,'state':'done' if phase=='ready' else 'running','phase':phase}))
    stack.enter_context(patch.object(map_ops,'checkpoint_restore_waiting',return_value=False))
    return stack

@pytest.mark.parametrize('gen,phase',[(4,'ready'),(3,'searching'),(3,'choosing')])
def test_stale_context_or_initial_search_cannot_be_interrupted(gen,phase):
    m,r=low_monitor()
    with ready_patch(m,gen,phase),patch.object(map_ops,'relocalize_impl') as restart:
        webui._apply_slam_trust_result(CONTEXT,r)
        restart.assert_not_called()

def test_concurrent_requests_cannot_launch_multiple_recoveries():
    m,r=low_monitor()
    with ready_patch(m),patch.object(map_ops,'relocalize_impl',return_value={'ok':True}) as restart,patch.object(webui,'_log_add'):
        with concurrent.futures.ThreadPoolExecutor(max_workers=4) as pool:
            list(pool.map(lambda _:webui._apply_slam_trust_result(CONTEXT,r),range(12)))
        restart.assert_called_once()

def test_checkpoint_wait_does_not_allow_recovery():
    m,r=low_monitor()
    with ready_patch(m),patch.object(map_ops,'checkpoint_restore_waiting',return_value=True),patch.object(map_ops,'relocalize_impl') as restart:
        webui._apply_slam_trust_result(CONTEXT,r);restart.assert_not_called()

class Time:
    def __init__(self,ns=0):self.nanoseconds=ns
    @classmethod
    def from_msg(cls,s):return cls(s.sec*10**9+s.nanosec)
def stamp(t):return NS(sec=int(t),nanosec=round((t-int(t))*1e9))
def transform(t=100.2):return NS(header=NS(stamp=stamp(t)),transform=NS(translation=NS(x=5.,y=6.,z=0.),rotation=NS(x=0.,y=0.,z=math.sin(math.pi/4),w=math.cos(math.pi/4))))
def aligned_setup(cache):
    from contextlib import ExitStack
    stack=ExitStack();buffer=Mock();buffer.lookup_transform.return_value=transform();buffer.lookup_transform_full.return_value=transform()
    stack.enter_context(patch.dict('sys.modules',{'rclpy':NS(time=NS(Time=Time))}))
    stack.enter_context(patch.object(webui,'_webui_node',NS(get_clock=lambda:NS(now=lambda:Time(100*10**9)))))
    stack.enter_context(patch.object(webui,'_tf_buffer',buffer))
    stack.enter_context(patch.object(webui,'_scan_evidence',collections.deque(cache)))
    return stack,buffer

def test_scan_time_and_sensor_origin_are_used_without_latest_pose_fallback():
    cache=[(3,NS(header=NS(stamp=stamp(t),frame_id='laser')),100.) for t in [99.5,99.7,99.9]]
    stack,buffer=aligned_setup(cache)
    with stack,patch.object(webui,'_live_pose_xytheta',side_effect=AssertionError('must not use latest robot pose')):
        rows,reason,_=webui._aligned_scan_evidence(3,90.)
    assert len(rows)==3 and not reason
    assert rows[-1]['pose']==pytest.approx((5,6,math.pi/2))
    call=buffer.lookup_transform_full.call_args.kwargs
    assert call['source_frame']=='laser' and call['source_time'].nanoseconds==99900000000
    assert call['target_time'].nanoseconds==0 and call['fixed_frame']=='odom'

def test_missing_historical_tf_does_not_fall_back_to_latest():
    stack,buffer=aligned_setup([(3,NS(header=NS(stamp=stamp(99.9),frame_id='laser')),100.)])
    with stack:
        buffer.lookup_transform_full.side_effect=RuntimeError('history missing')
        rows,reason,pending=webui._aligned_scan_evidence(3,90.)
    assert not rows and 'Historical' in reason and not pending

def test_old_epoch_and_stale_source_scan_are_not_scored():
    stack,buffer=aligned_setup([(2,NS(header=NS(stamp=stamp(99.9),frame_id='laser')),100.),(3,NS(header=NS(stamp=stamp(95.),frame_id='laser')),100.)])
    with stack:rows,reason,_=webui._aligned_scan_evidence(3,90.)
    assert not rows;buffer.lookup_transform_full.assert_not_called()


def test_sparse_fresh_data_does_not_silently_disable_the_guard():
    m=TrustMonitor()
    for n in range(12):
        r=m.observe(CONTEXT,n*2.,observations(n,(.2,)))
    assert r['kind']=='stale' and r['recovery_due']


def test_rtabmap_keeps_its_existing_runtime_check():
    with patch.object(map_ops,'active_algo',return_value='rtabmap'),patch.object(webui,'_legacy_localization_trust',return_value={'legacy':True}) as legacy,patch.object(webui,'_slam_localization_trust',side_effect=AssertionError('SLAM path called')):
        assert webui._localization_trust()=={'legacy':True}
        legacy.assert_called_once()


def test_runtime_scores_aligned_sensor_poses_and_exposes_batch_not_old_trend():
    m=TrustMonitor()
    rows=[{'key':('laser',i),'scan':object(),'pose':(5.,6.,1.),'source_stamp':99.+i*.1} for i in range(3)]
    with ready_patch(m),patch.object(map_ops,'active_algo',return_value='slam_toolbox'),patch.object(webui.localizers,'load_grid',return_value=object()),patch.object(webui,'_aligned_scan_evidence',return_value=(rows,'',False)),patch.object(webui.localizers,'scan_fit_of',side_effect=[(.8,'a'),(.9,'b'),(.1,'outlier')]) as score,patch.object(webui,'_live_pose_xytheta',side_effect=AssertionError('latest pose used')):
        out=webui._localization_trust()
    assert out['verdict']=='ok' and out['evidence_samples']==3 and out['method']=='scan_time_batch'
    assert out['fit']==.8 and score.call_count==3
    assert all(c.args[2]==(5.,6.,1.) for c in score.call_args_list)


@pytest.mark.parametrize("cutoff,expected", [
    (99.95, [99.56, 99.73, 99.90]),
    (99.60, [99.22, 99.39, 99.56]),
    (99.40, [99.22, 99.39]),
    (99.30, [99.22]),
])
def test_backfill_only_time_aligned_scans_inside_current_batch(cutoff, expected):
    # 99.05 is fresh but outside the 0.8s batch. Duplicate stamps count once.
    cache = [(3, NS(header=NS(stamp=stamp(t), frame_id='base_link')), 100.)
             for t in [99.05, 99.22, 99.22, 99.39, 99.56, 99.73, 99.90]]
    stack, buffer = aligned_setup(cache)

    def lookup(**kwargs):
        if kwargs['source_time'].nanoseconds > cutoff * 1e9:
            raise RuntimeError('extrapolation into the future')
        return transform()

    with stack:
        buffer.lookup_transform_full.side_effect = lookup
        rows, reason, _ = webui._aligned_scan_evidence(3, 90.)
    assert [row['source_stamp'] for row in rows] == pytest.approx(expected)
    assert ('extrapolation' in reason) == (len(expected) < 2)

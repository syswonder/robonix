"""Restore must show the checkpoint and wait before any localization starts."""
import json
import tempfile
from contextlib import ExitStack
from pathlib import Path
from types import SimpleNamespace as NS
import unittest
from unittest.mock import Mock, patch
from mapping_rbnx import map_ops, webui


def preview_grid(width=4, height=3):
    return NS(header=NS(frame_id='map'), data=[0]*(width*height),
              info=NS(width=width,height=height,resolution=.05,
                      origin=NS(position=NS(x=1.,y=2.),orientation=NS(x=0.,y=0.,z=0.,w=1.))))


class RestoreConfirmationTests(unittest.TestCase):
    def setUp(self):
        self.tmp=tempfile.TemporaryDirectory();self.addCleanup(self.tmp.cleanup)
        root=Path(self.tmp.name);self.source=root/'checkpoint';self.source.mkdir()
        (self.source/'posegraph.posegraph').write_bytes(b'native graph')
        (self.source/'posegraph.data').write_bytes(b'native scans')
        self.runtime=root/'runtime';self.runtime.mkdir()
        self.grid=preview_grid()
        self.session=Mock();self.ops=Mock(_base_frame='base_link',_odom_frame='odom',_map_frame='map')
        self.ops.stop_engine.return_value=(True,'stopped')
        self.session.store.validate.return_value=(self.source,{'metadata':{'frames':{'base':'base_link','odom':'odom','map':'map'}}})
        self.flow=Mock();self.flow.start.return_value=1
        self.live={'mode':'localization','map_id':'','generation':7}
        self.stack=ExitStack();self.addCleanup(self.stack.close)
        def mock(obj,name,**kw):return self.stack.enter_context(patch.object(obj,name,**kw))
        mock(map_ops,'active_algo',return_value='slam_toolbox')
        mock(map_ops,'_SLAM_REENTRY',new=None)
        mock(map_ops,'RUNTIME_DB_DIR',new=str(self.runtime))
        mock(map_ops,'_slam_session',return_value=self.session)
        mock(map_ops,'_get_node',return_value=Mock())
        mock(map_ops,'_engine',return_value=self.ops)
        mock(map_ops,'_saved_grid',return_value=self.grid)
        mock(map_ops,'map_engine',return_value='slam_toolbox')
        mock(map_ops,'_LOCALIZATION',new=self.flow)
        mock(map_ops.lifecycle,'current',side_effect=lambda:dict(self.live))
        def set_state(map_id,mode,**kw):self.live.update(map_id=map_id,mode=mode,generation=self.live['generation']+1)
        mock(map_ops.lifecycle,'set_state',side_effect=set_state)
        self.stop=mock(map_ops.localizers,'stop')
        self.stack.enter_context(patch('mapping_rbnx.slam_checkpoints.graph_tool',return_value='/bin/true'))
        def inspect(directory):
            Path(directory,'nodes.jsonl').write_text(json.dumps({'id':0,'pose':[0.,0.,0.]})+'\n')
            return {'nodes':1,'edges':0,'components':1}
        self.inspect=self.stack.enter_context(patch('mapping_rbnx.slam_checkpoints.inspect_graph',side_effect=inspect))

    def restore(self):return map_ops.restore_checkpoint_impl('a'*32,'b'*32)

    def test_restore_waits_with_correct_preview_and_does_not_start_search_or_mapping(self):
        def stopped():
            self.assertTrue(map_ops.checkpoint_restore_waiting())
            self.assertFalse(map_ops.relocalize_impl()['ok'])
            return True,'stopped'
        self.ops.stop_engine.side_effect=stopped
        out=self.restore()
        self.assertTrue(out['ok'],out)
        self.assertFalse(out['relocalizing'])
        self.assertEqual(out['checkpoint_restore']['state'],'waiting_for_position')
        self.assertIs(map_ops.checkpoint_restore_preview_grid(),self.grid)
        self.flow.start.assert_not_called()
        self.ops._start_mapping_node.assert_not_called()
        self.ops.snapshot.assert_not_called()
        self.assertEqual((self.source/'posegraph.data').read_bytes(),b'native scans')

    def test_confirmation_requires_ack_token_and_current_generation_then_starts_once(self):
        self.assertTrue(self.restore()['ok'])
        token=map_ops.checkpoint_restore_status_impl()['token']
        for bad_token,ack in [(token,False),(token,'true'),('stale',True),('',True)]:
            self.assertFalse(map_ops.confirm_checkpoint_restore_impl(bad_token,ack)['ok'])
        self.flow.start.assert_not_called()
        with patch.object(map_ops,'_LocalizationBackend') as backend:
            self.assertTrue(map_ops.confirm_checkpoint_restore_impl(token,True)['ok'])
            self.flow.start.assert_called_once()
            self.assertEqual(backend.call_args.kwargs['target_mode'],'mapping')
            self.assertFalse(map_ops.confirm_checkpoint_restore_impl(token,True)['ok'])
        self.assertFalse(map_ops.checkpoint_restore_waiting())
        self.assertEqual(map_ops.checkpoint_restore_status_impl()['state'],'localizing')
        self.assertIs(map_ops.checkpoint_restore_preview_grid(),self.grid)

    def test_changed_generation_invalidates_confirmation(self):
        self.restore();token=map_ops.checkpoint_restore_status_impl()['token']
        self.live['generation']+=1
        self.assertFalse(map_ops.confirm_checkpoint_restore_impl(token,True)['ok'])
        self.flow.start.assert_not_called()

    def test_manual_automatic_and_initialpose_entrypoints_cannot_bypass_wait(self):
        self.restore()
        with patch.object(map_ops,'_get_node') as node:
            self.assertFalse(map_ops.relocalize_impl()['ok'])
            self.assertFalse(map_ops.pose_estimate_impl(0.,0.,0.)['ok'])
            self.assertFalse(map_ops.switch_mode_impl('mapping')['ok'])
            node.assert_not_called()
        self.assertFalse(map_ops._begin_relocalization(Mock(),self.ops,'/unused','',None)[0])
        self.flow.start.assert_not_called()
        with patch.object(map_ops,'relocalize_impl') as relocalize, patch.object(map_ops.localizers,'load_grid') as load:
            with patch('mapping_rbnx.webui.time.time',return_value=100000.):
                for _ in range(3):
                    webui._enforce_trust(False,'',0.)
                    self.assertEqual(webui._localization_trust(),{})
            relocalize.assert_not_called();load.assert_not_called()
        self.assertEqual(webui._localization_state()['phase'],'waiting_for_position')

    def test_cold_load_failure_leaves_existing_target_and_engine_untouched(self):
        previous={'source':'old'};map_ops._SLAM_REENTRY=previous
        self.inspect.side_effect=ValueError('bad native pair')
        self.assertFalse(self.restore()['ok'])
        self.assertIs(map_ops._SLAM_REENTRY,previous)
        self.ops.stop_engine.assert_not_called();self.flow.cancel.assert_not_called()
        self.assertEqual(list(self.runtime.iterdir()),[])

    def test_invalid_checkpoint_hash_never_stops_engine(self):
        self.session.store.validate.side_effect=ValueError('checkpoint integrity failed')
        self.assertFalse(self.restore()['ok'])
        self.ops.stop_engine.assert_not_called();self.flow.cancel.assert_not_called()

    def test_failed_stop_restores_previous_target_without_pending_preview(self):
        previous={'source':'old'};map_ops._SLAM_REENTRY=previous
        self.ops.stop_engine.return_value=(False,'stop failed')
        self.assertFalse(self.restore()['ok'])
        self.assertIs(map_ops._SLAM_REENTRY,previous)
        self.assertEqual(list(self.runtime.iterdir()),[])
        self.flow.start.assert_not_called()

    def test_new_mapping_abandons_old_confirmation_token(self):
        self.restore();token=map_ops.checkpoint_restore_status_impl()['token']
        self.ops._start_mapping_node.return_value=(True,'new graph')
        self.assertTrue(map_ops.start_mapping_impl()['ok'])
        self.assertIsNone(map_ops._SLAM_REENTRY)
        self.assertFalse(map_ops.confirm_checkpoint_restore_impl(token,True)['ok'])

    def test_normal_continued_mapping_still_starts_without_checkpoint_confirmation(self):
        with patch.object(map_ops,'_LocalizationBackend'):
            out=map_ops.start_mapping_impl('test_3f',_source=str(self.source))
        self.assertTrue(out['ok'],out)
        self.assertTrue(out['relocalizing'])
        self.flow.start.assert_called_once()
        self.assertFalse(map_ops.checkpoint_restore_waiting())

    def test_rtabmap_restore_remains_unsupported_without_touching_session(self):
        with patch.object(map_ops,'active_algo',return_value='rtabmap'),patch.object(map_ops,'_slam_session') as session:
            self.assertFalse(self.restore()['ok'])
            session.assert_not_called()

    def test_preview_cannot_be_reported_as_live_pose_or_saved_mapping(self):
        self.restore()
        with patch.object(map_ops,'_get_node') as node:
            self.assertFalse(map_ops.get_pose_impl()['ok'])
            node.assert_not_called()
        self.assertFalse(map_ops._save_slam_map('new','/unused','')['ok'])

    def test_unavailable_ros_keeps_confirmation_pending(self):
        self.restore();token=map_ops.checkpoint_restore_status_impl()['token']
        with patch.object(map_ops,'_get_node',return_value=None):
            self.assertFalse(map_ops.confirm_checkpoint_restore_impl(token,True)['ok'])
        self.assertTrue(map_ops.checkpoint_restore_waiting())
        self.flow.start.assert_not_called()

    def test_stale_control_requests_cannot_change_generation_during_restore(self):
        import threading
        for command in (map_ops.relocalize_impl,lambda:map_ops.pose_estimate_impl(0.,0.,0.)):
            self.live.update(mode='localization',map_id='oldmap',generation=7)
            map_ops._SLAM_REENTRY=None
            self.flow.snapshot.return_value={'map_id':'oldmap','generation':7,'phase':'ready','state':'done','run_id':1}
            entered,finished=threading.Event(),threading.Event();result=[]
            def run():
                entered.set()
                result.append(command())
                finished.set()
            with patch.object(map_ops.lifecycle,'mark_reset') as reset:
                with map_ops._SLAM_COMMAND:
                    thread=threading.Thread(target=run,daemon=True);thread.start()
                    self.assertTrue(entered.wait(1))
                    self.assertFalse(finished.wait(.02))
                    self.assertTrue(self.restore()['ok'])
                self.assertTrue(finished.wait(1));thread.join(timeout=1)
                self.assertFalse(result[0]['ok'])
                reset.assert_not_called()

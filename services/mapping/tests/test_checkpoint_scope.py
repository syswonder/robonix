"""Checkpoint lists are scoped by session, never by an empty map name."""
import json,tempfile,unittest
from pathlib import Path
from unittest.mock import Mock,patch
from mapping_rbnx import map_ops
from mapping_rbnx.slam_checkpoints import CheckpointStore

class CheckpointScopeTests(unittest.TestCase):
    def setUp(self):
        self.session=Mock()
        self.session.status.return_value={'state':'mapping','session_id':'a'*32,'base_map_id':''}
        self.session._metadata={'restored_from':{'session_id':'b'*32,'checkpoint_id':'c'*32}}
        self.session.store.list.side_effect=lambda sid=None:[{'session_id':sid or 'ALL'}]
        self.live={'mode':'mapping','map_id':'','generation':5}
        for obj,name,kwargs in [(map_ops,'active_algo',{'return_value':'slam_toolbox'}),(map_ops,'_slam_session',{'return_value':self.session}),(map_ops.lifecycle,'current',{'side_effect':lambda:dict(self.live)}),(map_ops,'checkpoint_restore_status_impl',{'return_value':{'state':'none','preview':False}})]:
            p=patch.object(obj,name,**kwargs);p.start();self.addCleanup(p.stop)
    def test_default_queries_only_current_unnamed_session(self):
        out=map_ops.list_checkpoints_impl()
        self.assertEqual(out['scope'],'current');self.assertEqual(out['checkpoints'],[{'session_id':'a'*32}])
        self.session.store.list.assert_called_once_with('a'*32)
    def test_parent_is_explicit_and_all_is_opt_in(self):
        self.assertEqual(map_ops.list_checkpoints_impl('parent')['checkpoints'][0]['session_id'],'b'*32)
        self.assertEqual(map_ops.list_checkpoints_impl('all')['checkpoints'][0]['session_id'],'ALL')
        self.session.store.list.assert_called_with()
    def test_loaded_other_map_does_not_reuse_suspended_session(self):
        self.live.update(mode='localization',map_id='different')
        self.assertEqual(map_ops.list_checkpoints_impl()['checkpoints'],[])
        self.assertEqual(map_ops.list_checkpoints_impl('parent')['checkpoints'],[])
        self.session.store.list.assert_not_called()
    def test_idle_fresh_map_has_no_current_session(self):
        self.session.status.return_value['state']='idle'
        self.assertEqual(map_ops.list_checkpoints_impl()['checkpoints'],[])
        self.session.store.list.assert_not_called()
    def test_waiting_restore_shows_selected_snapshot_session(self):
        with patch.object(map_ops,'checkpoint_restore_status_impl',return_value={'preview':True,'session_id':'d'*32}):
            out=map_ops.list_checkpoints_impl()
            self.assertEqual(out['context']['session_id'],'d'*32)
            self.session.store.list.assert_called_once_with('d'*32)
            self.assertEqual(map_ops.list_checkpoints_impl('parent')['checkpoints'],[])
    def test_invalid_scope_never_reads_store(self):
        self.assertFalse(map_ops.list_checkpoints_impl('../bad')['ok']);self.session.store.list.assert_not_called()
    def test_store_lists_provenance_and_filters_without_modifying_manifests(self):
        with tempfile.TemporaryDirectory() as root:
            store=CheckpointStore(root)
            for sid,base,parent in [('a'*32,'map_A',None),('b'*32,'map_B',{'session_id':'a'*32,'checkpoint_id':'c'*32})]:
                d=Path(root)/sid/('c'*32);d.mkdir(parents=True)
                manifest=dict(session_id=sid,checkpoint_id='c'*32,created_at=1,reason='periodic',graph={},capture_ms=1,total_ms=2,parent_id=None,metadata={'base_map_id':base,'restored_from':parent})
                (d/'manifest.json').write_text(json.dumps(manifest))
            before={str(p):p.read_bytes() for p in Path(root).rglob('manifest.json')}
            self.assertEqual(len(store.list()),2)
            row=store.list('b'*32)[0]
            self.assertEqual(row['base_map_id'],'map_B');self.assertEqual(row['restored_from']['session_id'],'a'*32)
            self.assertEqual(before,{str(p):p.read_bytes() for p in Path(root).rglob('manifest.json')})

"""Working local rebuilds stay out of the saved-map library until final Save."""
import json,tempfile,unittest
from pathlib import Path
from unittest.mock import patch
from mapping_rbnx import map_ops,slam_regions as regions

class TemporaryRebuildTests(unittest.TestCase):
    def setUp(self):
        # Imported unittest base is not inherited, to avoid duplicate collection.
        from test_checkpoint_restore_confirmation import RestoreConfirmationTests
        self.f=RestoreConfirmationTests();self.f.setUp();self.addCleanup(self.f.doCleanups)
        self.root=Path(self.f.tmp.name);self.maps=self.root/'maps';self.maps.mkdir()
        self.f.stack.enter_context(patch.object(map_ops,'MAPS_DIR',str(self.maps)))
        self.f.stack.enter_context(patch.object(map_ops,'_LOCAL_REBUILD_PREPARATIONS',{}))
        def prepare(root,base,name,bounds,**kw):
            work=Path(kw['_destination_root'])/name;work.mkdir();(work/'posegraph.data').write_bytes(b'working')
            return {'artifact_path':str(work),'local_update':{'source_map_id':base,'temporary':True}}
        self.prepare=self.f.stack.enter_context(patch.object(regions,'prepare',side_effect=prepare))
    def create(self):return map_ops.prepare_local_rebuild_impl('base',polygon=[[0,0],[2,0],[0,2]])
    def test_prepare_has_no_named_map_and_no_engine_operation(self):
        out=self.create();self.assertTrue(out['ok']);self.assertTrue(out['temporary']);self.assertNotIn('map_id',out)
        self.assertEqual(list(self.maps.iterdir()),[])
        token=out['preparation_id'];record=map_ops._LOCAL_REBUILD_PREPARATIONS[token]
        self.assertTrue(Path(record['source']).is_dir());self.assertTrue(Path(record['source']).is_relative_to(self.f.runtime))
        self.f.flow.start.assert_not_called();self.f.ops.stop_engine.assert_not_called()
    def test_unknown_tokens_bad_placement_and_changed_context_cannot_start(self):
        token=self.create()['preparation_id']
        with patch.object(map_ops,'start_mapping_impl') as start:
            for key,ack in [('missing',True),([],True),(token,False),(token,'true')]:self.assertFalse(map_ops.start_local_rebuild_impl(key,ack)['ok'])
            self.f.live['generation']+=1
            self.assertFalse(map_ops.start_local_rebuild_impl(token,True)['ok']);start.assert_not_called()
    def test_confirm_starts_private_source_once_and_never_named_map(self):
        token=self.create()['preparation_id'];source=map_ops._LOCAL_REBUILD_PREPARATIONS[token]['source']
        with patch.object(map_ops,'start_mapping_impl',return_value={'ok':True}) as start:
            self.assertTrue(map_ops.start_local_rebuild_impl(token,True)['ok'])
            start.assert_called_once_with('',_source=source)
            self.assertFalse(map_ops.start_local_rebuild_impl(token,True)['ok'])
        self.assertEqual(list(self.maps.iterdir()),[])
    def test_abandoned_preparations_pruned_but_current_source_kept(self):
        first=self.create()['preparation_id'];old=map_ops._LOCAL_REBUILD_PREPARATIONS[first]
        second=self.create()['preparation_id'];self.assertFalse(Path(old['workspace']).exists());self.assertNotIn(first,map_ops._LOCAL_REBUILD_PREPARATIONS)
        kept=map_ops._LOCAL_REBUILD_PREPARATIONS[second]
        with patch.object(map_ops,'_SLAM_REENTRY',{'source':kept['source']}):
            third=self.create()['preparation_id']
            self.assertTrue(Path(kept['source']).is_dir());self.assertIn(second,map_ops._LOCAL_REBUILD_PREPARATIONS);self.assertIn(third,map_ops._LOCAL_REBUILD_PREPARATIONS)
    def test_failure_removes_private_workspace_and_preserves_maps(self):
        self.prepare.side_effect=ValueError('bad geometry')
        out=self.create();self.assertFalse(out['ok'])
        self.assertEqual(list(self.f.runtime.iterdir()),[]);self.assertEqual(list(self.maps.iterdir()),[])
    def test_update_provenance_survives_checkpoint_and_final_save(self):
        preparation={'source_map_id':'base','temporary':True,'bounds':[0,0,2,2]}
        (self.f.source/'manifest.json').write_text(json.dumps({'metadata':{'local_update':preparation}}))
        self.assertEqual(map_ops._local_update_provenance(self.f.source),preparation)
        self.f.live['mode']='mapping';self.f.session._metadata={'local_update':preparation}
        self.f.session.status.return_value={'base_map_id':'','session_id':'session'}
        self.f.session.capture.return_value={'engine_parameters':{'resolution':.05}}
        staging=self.root/'staging';staging.mkdir();published={}
        def publish(stage,dest):published.update(json.loads((Path(stage)/'local-update-history.json').read_text()));self.assertFalse((Path(stage)/'local-update.json').exists())
        with patch('mapping_rbnx.slam_checkpoints.inspect_graph',return_value={'nodes':1}),patch.object(map_ops,'_staging_dir',return_value=str(staging)),patch('mapping_rbnx.slam_checkpoints.validate_reference',return_value={}),patch.object(map_ops,'_write_meta_fields'),patch.object(map_ops,'_atomic_publish_map_dir',side_effect=publish),patch.object(map_ops,'_mark_finalized'):
            out=map_ops._save_slam_map('final',str(self.maps/'final'),'')
        self.assertTrue(out['ok'],out);self.assertEqual(published['preparation'],preparation);self.assertEqual(published['saved_from'],'base')

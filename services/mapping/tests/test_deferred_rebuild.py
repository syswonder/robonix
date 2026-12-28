"""Pending topology stays private; only verified, connected cleaned maps publish."""
import hashlib
import importlib.util
import json
import os
from pathlib import Path
import shutil
from unittest.mock import Mock
import pytest
from mapping_rbnx import engines, map_ops, slam_regions as regions


def pending():
    return {'policy':'defer_empty_scans_v3','pending_cleanup':True,
            'prepared_node_ids':[0,1,2,3,4], 'empty_node_ids':[2],
            'bounds':[-.4,-.4,.4,.4], 'margin_m':.05, 'source_map_id':'base'}


def test_guard_is_scoped_to_mapping_node(tmp_path, monkeypatch):
    path=Path(__file__).resolve().parents[1]/'launch/slam_toolbox_2d.launch.py'
    spec=importlib.util.spec_from_file_location('regional_launch_test',path)
    launch=importlib.util.module_from_spec(spec);spec.loader.exec_module(launch)
    monkeypatch.setattr(launch,'_PKG_DIR',str(tmp_path))
    assert launch.regional_rebuild_environment(False)=={}
    with pytest.raises(RuntimeError,match='build'):
        launch.regional_rebuild_environment(True)
    library=tmp_path/'rbnx-build/slam-graph-tool/libslam_rebuild_matching.so'
    library.parent.mkdir(parents=True);library.write_bytes(b'fixture')
    monkeypatch.delenv('LD_PRELOAD',raising=False)
    assert launch.regional_rebuild_environment(True)=={'LD_PRELOAD':str(library)}


def test_mapping_request_enables_guard_for_pending_preparation(tmp_path, monkeypatch):
    (tmp_path/'local-update.json').write_text(json.dumps(pending()))
    (tmp_path/'occupancy.yaml').write_text('resolution: 0.05\n')
    ops=engines.SlamToolboxOps()
    monkeypatch.setattr(ops,'graph_ready',lambda _: (True,'ready'))
    request=Mock(return_value=(True,'requested'));monkeypatch.setattr(ops,'_request_engine',request)
    assert ops._start_mapping_node(str(tmp_path),(0,0,0),(0,0,0))[0]
    assert 'regional_rebuild:=true' in request.call_args.args[1]
    (tmp_path/'local-update.json').unlink()
    assert ops._start_mapping_node(str(tmp_path),(0,0,0),(0,0,0))[0]
    assert 'regional_rebuild:=true' not in request.call_args.args[1]


@pytest.fixture
def native_fixture(monkeypatch):
    directory=os.environ.get('REGIONAL_NATIVE_TEST_DIR')
    if not directory:
        pytest.skip('set REGIONAL_NATIVE_TEST_DIR after native deferred_corridor_rebuild test')
    directory=Path(directory)
    monkeypatch.setenv('MAPPING_SLAM_REGION_TOOL',str(directory/'slam_region_tool'))
    renderer=os.environ.get('REGIONAL_NATIVE_RENDERER',str(directory/'slam_graph_tool'))
    monkeypatch.setenv('MAPPING_SLAM_GRAPH_TOOL',renderer)
    return directory/'deferred-fixture'


def snapshot(root, stem, destination):
    for suffix in ('.posegraph','.data'):
        shutil.copy2(root/(stem+suffix),destination/('posegraph'+suffix))


def fingerprints(directory):
    return {n:hashlib.sha256((directory/n).read_bytes()).hexdigest() for n in regions.GRAPH_FILES}


def test_finalize_refuses_unbridged_corridor_without_modifying_snapshot(tmp_path,native_fixture):
    snapshot(native_fixture,'partial',tmp_path);before=fingerprints(tmp_path)
    with pytest.raises(ValueError,match='continue scanning'):
        regions.finalize(tmp_path,pending(),.05)
    assert fingerprints(tmp_path)==before
    assert not (tmp_path/'local-update-finalization.json').exists()


def test_finalize_accepts_rescanned_corridor_and_preserves_poses(tmp_path,native_fixture):
    snapshot(native_fixture,'rescanned',tmp_path)
    regions.inspect_graph(tmp_path,.05)
    before={n['id']:n for n in map(json.loads,(tmp_path/'nodes.jsonl').read_text().splitlines())}
    result=regions.finalize(tmp_path,pending(),.05)
    assert result['after']['components']==1 and result['retired_node_ids']==[2]
    assert result['new_region_scans']>0 and result['pending_cleanup'] is False
    nodes={n['id']:n for n in map(json.loads,(tmp_path/'nodes.jsonl').read_text().splitlines())}
    assert all(n==before[i] for i,n in nodes.items())
    assert regions.pending_update(tmp_path) is None


@pytest.mark.parametrize('mode',['partial','rescanned'])
def test_save_only_publishes_connected_clean_copy(tmp_path,native_fixture,monkeypatch,mode):
    live=tmp_path/'live';live.mkdir();snapshot(native_fixture,mode,live)
    before=fingerprints(live)
    prepared=native_fixture/'prepared'
    regions.inspect_graph(prepared,.05)
    reference={str(n['id']):n['pose'] for n in map(json.loads,(prepared/'nodes.jsonl').read_text().splitlines())}
    metadata=pending()
    session=Mock();session._metadata={'local_update':metadata,'reference_nodes':reference}
    session.status.return_value={'session_id':'session','base_map_id':''}
    def capture(destination):
        for name in regions.GRAPH_FILES:shutil.copy2(live/name,Path(destination)/name)
        return {'engine_parameters':{'resolution':.05}}
    session.capture.side_effect=capture
    stage=tmp_path/'stage';stage.mkdir();destination=tmp_path/'published'
    monkeypatch.setattr(map_ops,'active_algo',lambda:'slam_toolbox')
    monkeypatch.setattr(map_ops,'checkpoint_restore_status_impl',lambda:{'preview':False})
    monkeypatch.setattr(map_ops,'_slam_session',lambda:session)
    monkeypatch.setattr(map_ops.lifecycle,'current',lambda:{'mode':'mapping'})
    monkeypatch.setattr(map_ops,'_staging_dir',lambda _:str(stage))
    monkeypatch.setattr(map_ops,'_write_meta_fields',lambda *_:None)
    monkeypatch.setattr(map_ops,'_atomic_publish_map_dir',lambda source,target:os.rename(source,target))
    finalized=Mock();monkeypatch.setattr(map_ops,'_mark_finalized',finalized)
    result=map_ops._save_slam_map('published',str(destination),'')
    assert fingerprints(live)==before
    assert metadata['pending_cleanup'] is True
    if mode=='partial':
        assert result['ok'] is False and not destination.exists()
        assert 'continue scanning' in result['detail']
        assert not stage.exists()
        finalized.assert_not_called()
    else:
        assert result['ok'],result
        assert json.loads((destination/'graph.json').read_text())['components']==1
        history=json.loads((destination/'local-update-history.json').read_text())
        assert history['preparation']['pending_cleanup'] is False
        assert history['preparation']['finalization']['retired_node_ids']==[2]
        assert regions.pending_update(destination) is None
        finalized.assert_called_once()

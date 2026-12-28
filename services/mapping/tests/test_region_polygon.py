import json
from pathlib import Path
from types import SimpleNamespace as NS
import pytest
from mapping_rbnx.region_geometry import polygon_of,contains
from mapping_rbnx import slam_regions as regions
from test_slam_regions import base

@pytest.mark.parametrize('points',[None,[],[[0,0],[1,1]],[[0,0],[1,1],[2,2]],[[0,0],[2,2],[0,2],[2,0]],[[0,0],[1,0],[1,1],[0,0],[0,1]],[[0,0],[True,1],[1,1]],[[0,0],[float('nan'),0],[1,1]],[[0,0],[2,0],[1,0],[1,1]]])
def test_invalid_polygon(points):
    with pytest.raises(ValueError):polygon_of(points)

def test_concave_geometry_is_not_bounding_box():
    p=polygon_of([[0,0],[3,0],[3,1],[1,1],[1,3],[0,3],[0,0]])
    assert len(p)==6
    assert contains(p,[.5,2]) and not contains(p,[2,2])
    assert contains(p,[1,2]) and contains(p,[1.04,2],.05)
    assert not contains(p,[1.06,2],.05)
    assert contains(list(reversed(p)),[.5,2])

def test_start_outside_actual_polygon_but_inside_its_bounds_is_allowed(tmp_path):
    from mapping_rbnx.localizers import _Grid
    grid=_Grid(4,4,bytearray(16),bytearray([1]*16),1.,[0,0,0])
    (tmp_path/'local-update.json').write_text(json.dumps({'bounds':[0,0,3,3],'margin_m':.05,'polygon':[[0,0],[3,0],[3,1],[1,1],[1,3],[0,3]]}))
    assert regions.retained_start(tmp_path,[2,2,0],grid) is None
    assert 'outside' in regions.retained_start(tmp_path,[.5,2,0],grid)

@pytest.mark.parametrize('temporary',[False,True])
def test_polygon_prepare_preserves_source_and_passes_exact_vertices(tmp_path,monkeypatch,temporary):
    source=base(tmp_path)
    original={n:(source/n).read_bytes() for n in regions.GRAPH_FILES}
    def inspect(d,*args):
        Path(d,'nodes.jsonl').write_text('{"id":0,"pose":[0,0,0]}\n{"id":1,"pose":[1,0,0]}\n{"id":2,"pose":[2,0,0]}\n{"id":3,"pose":[3,0,0]}\n')
        return {'nodes':4,'edges':3,'components':1}
    monkeypatch.setattr(regions,'inspect_graph',inspect)
    calls=[]
    def run(cmd,**kwargs):
        calls.append(cmd)
        if '--verify-pair' not in cmd:
            assert cmd[-2]=='--polygon'
            assert Path(cmd[-1]).read_text()=='0 0\n3 0\n0 3\n'
            assert cmd[1]=='--prepare'
            d=Path(cmd[3]);(d/'nodes.jsonl').write_text('{"id":0,"pose":[0,0,0]}\n{"id":1,"pose":[1,0,0]}\n{"id":2,"pose":[2,0,0]}\n{"id":3,"pose":[3,0,0]}\n')
            (d/'region-scans.jsonl').write_text(''.join(json.dumps({'id':i,'remaining_valid':10})+'\n' for i in range(4)))
            for n in regions.GRAPH_FILES:(d/n).write_bytes(b'edited')
            (d/'region-native.json').write_text(json.dumps({'policy':'defer_empty_scans_v3','removed_scans':0,'removed_edges':0,'empty_scans':0}))
        return NS(returncode=0,stderr='')
    monkeypatch.setattr(regions.subprocess,'run',run)
    runtime=tmp_path/'runtime' if temporary else None
    m=regions.prepare(tmp_path,'base','branch',polygon=[[0,0],[3,0],[0,3]],_destination_root=runtime)['local_update']
    assert m['temporary'] is temporary
    if temporary:
        assert not (tmp_path/'branch').exists()
        assert (runtime/'branch/local-update.json').is_file()
        assert not (tmp_path/'.region-update.lock').exists()
    assert m['bounds']==[0,0,3,3] and m['polygon']==[[0,0],[3,0],[0,3]]
    assert len(calls)==2 and m['native_pair_verified']
    assert {n:(source/n).read_bytes() for n in regions.GRAPH_FILES}==original

def test_conflicting_bounds_and_polygon_are_rejected_before_native(tmp_path):
    with pytest.raises(ValueError,match='match polygon'):
        regions.prepare(tmp_path,'base','branch',[0,0,4,4],polygon=[[0,0],[3,0],[0,3]])

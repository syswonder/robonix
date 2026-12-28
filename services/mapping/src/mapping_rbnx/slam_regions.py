# SPDX-License-Identifier: MulanPSL-2.0
"""Create an immutable SLAM Toolbox branch with selected observations retired."""
from __future__ import annotations
import fcntl
import hashlib
import json
import math
import os
from pathlib import Path
import shutil
import subprocess
import tempfile
import time
import yaml
from .grid_edits import map_directory
from .region_geometry import polygon_of, contains
from .slam_checkpoints import GRAPH_FILES, inspect_graph

def bounds_of(value):
    if not isinstance(value, (list, tuple)) or len(value) != 4:
        raise ValueError('bounds must be [xmin, ymin, xmax, ymax] in map meters')
    if any(isinstance(x, bool) or not isinstance(x, (int, float)) for x in value):
        raise ValueError('bounds must contain numbers')
    x0, y0, x1, y1 = map(float, value)
    if not all(math.isfinite(x) for x in (x0, y0, x1, y1)) or x0 >= x1 or y0 >= y1:
        raise ValueError('bounds must be finite and have positive width and height')
    return [x0, y0, x1, y1]

def fingerprint(source):
    return {name: hashlib.sha256((source/name).read_bytes()).hexdigest() for name in GRAPH_FILES}

def excluded_ray(manifest):
    """Match the native editor: rays crossing cleared space carry no evidence."""
    from .region_geometry import contains, segments_intersect, distance_to_segment
    x0,y0,x1,y1 = bounds_of(manifest['bounds'])
    margin = float(manifest['margin_m'])
    if manifest.get('polygon'):
        polygon = polygon_of(manifest['polygon'])
    else:
        # The native rectangle editor expands each axis, including its square
        # corners. A metric polygon margin would incorrectly round them off.
        polygon = [[x0-margin,y0-margin], [x1+margin,y0-margin],
                   [x1+margin,y1+margin], [x0-margin,y1+margin]]
        margin = 0.
    edges = list(zip(polygon, polygon[1:]+polygon[:1]))
    def intersects(ox, oy, ex, ey):
        a,b = [ox,oy],[ex,ey]
        if contains(polygon,a,margin) or contains(polygon,b,margin):
            return True
        if a == b:
            return False
        return any(segments_intersect(a,b,c,d) or
                   min(distance_to_segment(c,a,b), distance_to_segment(d,a,b)) <= margin+1e-10
                   for c,d in edges)
    return intersects


def retained_start(directory, pose, grid):
    """Return a reason if a local rebuild is being initialized in retired space."""
    path = Path(directory)/'local-update.json'
    manifest = json.loads(path.read_text()) if path.is_file() else pending_update(directory)
    if not manifest:
        return None
    x0,y0,x1,y1 = bounds_of(manifest['bounds'])
    margin = float(manifest['margin_m'])
    x,y = pose[:2]
    selected = contains(polygon_of(manifest["polygon"]), [x,y], margin) if manifest.get("polygon") else x0-margin <= x <= x1+margin and y0-margin <= y <= y1+margin
    if selected:
        return 'start local rebuilding outside the selected region, in retained observed space'
    index = grid._index(x,y)
    if index is None or not grid.known[index] or grid.cells[index]:
        return 'start local rebuilding on retained known free space'
    return None

def validate_retained_graph(baseline_nodes, output, before, after, native):
    retained_nodes = {n['id']: n for n in map(json.loads, (output/'nodes.jsonl').read_text().splitlines())}
    observations = {n['id']: n for n in map(json.loads, (output/'region-scans.jsonl').read_text().splitlines())}
    retired = set(baseline_nodes) - set(retained_nodes)
    if (after['components'] != 1 or not retained_nodes
            or after['nodes'] != len(retained_nodes)
            or before['nodes'] - after['nodes'] != native['removed_scans']
            or native['removed_scans'] != native['empty_scans']
            or before['edges'] - after['edges'] != native['removed_edges']
            or set(observations) != set(baseline_nodes)):
        raise ValueError('region edit produced inconsistent retained graph')
    if any(baseline_nodes.get(i) != n for i, n in retained_nodes.items()):
        raise ValueError('region edit changed retained node identities or poses')
    if (any(observations[i]['remaining_valid'] != 0 for i in retired)
            or any(observations[i]['remaining_valid'] <= 0 for i in retained_nodes)):
        raise ValueError('region edit retained empty observations or retired usable scans')

def validate_prepared_graph(baseline_nodes, output, before, after, native):
    nodes = {n['id']: n for n in map(json.loads, (output/'nodes.jsonl').read_text().splitlines())}
    observations = {n['id']: n for n in map(json.loads, (output/'region-scans.jsonl').read_text().splitlines())}
    if (nodes != baseline_nodes or set(observations) != set(nodes)
            or after['components'] != 1 or after['nodes'] != before['nodes']
            or after['edges'] != before['edges'] or native['removed_scans'] != 0
            or native['removed_edges'] != 0
            or native['empty_scans'] != sum(n['remaining_valid'] == 0 for n in observations.values())):
        raise ValueError('temporary rebuild changed topology/poses or has inconsistent observations')
    return sorted(i for i, n in observations.items() if n['remaining_valid'] == 0)


def region_tool():
    return os.environ.get('MAPPING_SLAM_REGION_TOOL', str(
        Path(__file__).resolve().parents[2]/'rbnx-build/slam-graph-tool/slam_region_tool'))


def pending_update(directory):
    """Only pending preparations/checkpoints enable the mapping adapter."""
    directory = Path(directory)
    for name in ('local-update.json', 'manifest.json'):
        path = directory/name
        if not path.is_file():
            continue
        value = json.loads(path.read_text())
        metadata = value if name == 'local-update.json' else value.get('metadata', {}).get('local_update')
        if metadata and metadata.get('pending_cleanup') is True:
            if metadata.get('policy') != 'defer_empty_scans_v3':
                raise ValueError('unsupported pending regional-rebuild policy')
            return metadata
    return None


def finalize(directory, preparation, resolution):
    """Clean a staged snapshot only; failed finalization never touches live state."""
    if preparation.get('pending_cleanup') is not True:
        return None
    directory = Path(directory)
    if preparation.get('policy') != 'defer_empty_scans_v3':
        raise ValueError('unsupported pending regional-rebuild policy')
    before = inspect_graph(directory, resolution)
    baseline = {n['id']: n for n in map(json.loads, (directory/'nodes.jsonl').read_text().splitlines())}
    original_ids = set(preparation['prepared_node_ids'])
    if not original_ids <= set(baseline):
        raise ValueError('rebuild snapshot lost baseline nodes')
    with tempfile.TemporaryDirectory(prefix='.regional-final-', dir=directory.parent) as tmp:
        output = Path(tmp)
        proc = subprocess.run([region_tool(), '--retire-empty', str(directory/'posegraph'), str(output)],
                              capture_output=True, text=True, timeout=180)
        if proc.returncode:
            raise ValueError('regional rebuild is not ready to save: '+proc.stderr[-1000:])
        verified = subprocess.run([region_tool(), '--verify-pair', str(output/'posegraph')],
                                  capture_output=True, text=True, timeout=120)
        if verified.returncode:
            raise ValueError('final Mapper/Dataset verification failed: '+verified.stderr[-1000:])
        after = inspect_graph(output, resolution)
        native = json.loads((output/'region-native.json').read_text())
        if native.get('policy') != 'retire_empty_scans_v2':
            raise ValueError('region tool is outdated; rebuild slam_region_tool')
        validate_retained_graph(baseline, output, before, after, native)
        nodes = {n['id']: n for n in map(json.loads, (output/'nodes.jsonl').read_text().splitlines())}
        if not set(preparation.get('empty_node_ids', [])) <= (set(baseline)-set(nodes)):
            raise ValueError('temporary empty nodes unexpectedly acquired observations')
        new_scans = set(nodes)-original_ids
        if not new_scans:
            raise ValueError('continue scanning the selected region before saving; no new usable scans')
        polygon = preparation.get('polygon')
        x0, y0, x1, y1 = bounds_of(preparation['bounds'])
        in_region = [i for i in new_scans if (
            contains(polygon, nodes[i]['pose'][:2]) if polygon else
            x0 <= nodes[i]['pose'][0] <= x1 and y0 <= nodes[i]['pose'][1] <= y1)]
        if not in_region:
            raise ValueError('continue scanning inside the selected region before saving')
        result = dict(schema=1, policy='finalize_regional_rebuild_v3', pending_cleanup=False,
                      before=before, after=after, native=native, new_observed_scans=len(new_scans), new_region_scans=len(in_region),
                      retired_node_ids=sorted(set(baseline)-set(nodes)), pair_verified=True)
        # This directory is an unpublished save staging area. Publication remains
        # atomic at the existing caller, after reference/health validation.
        for path in output.iterdir():
            if path.is_file():
                shutil.copy2(path, directory/path.name)
        (directory/'local-update-finalization.json').write_text(json.dumps(result, indent=2))
        return result


def prepare(root, base_map_id, map_id, bounds=None, *, polygon=None, _destination_root=None):
    """Publish a new map, never modify the source or start robot movement.

    Selected historical rays are invalidated in both archives. Empty scan
    vertices retain topology until final save; retained poses stay fixed. Initialization and incremental mapping
    subsequently use the usual verified mapping workflow on the derived map.
    """
    root = Path(root).resolve()
    work_root = Path(_destination_root).resolve() if _destination_root is not None else root
    source, destination = map_directory(root, base_map_id), map_directory(work_root, map_id)
    if polygon is not None:
        polygon = polygon_of(polygon)
        derived_bounds = [min(p[0] for p in polygon), min(p[1] for p in polygon), max(p[0] for p in polygon), max(p[1] for p in polygon)]
        if bounds is not None and bounds_of(bounds) != derived_bounds:
            raise ValueError('bounds must match polygon extent')
        bounds = derived_bounds
    else:
        bounds = bounds_of(bounds)
    if source == destination or destination.exists():
        raise ValueError('choose a new map_id; existing maps are immutable')
    meta = yaml.safe_load((source/'meta.yaml').read_text()) or {}
    if meta.get('engine') != 'slam_toolbox':
        raise ValueError('local graph updates are only supported for slam_toolbox')
    active = source/'.grid-edits/active'
    if active.exists() and active.read_text().strip() != 'original':
        raise ValueError('this map has separate raster edits; use an unedited graph map for local rebuilding')
    occupancy = yaml.safe_load((source/'occupancy.yaml').read_text())
    resolution = float(occupancy['resolution'])
    if not math.isfinite(resolution) or resolution <= 0:
        raise ValueError('invalid map resolution')
    tool = region_tool()
    work_root.mkdir(parents=True, exist_ok=True)
    with (work_root/'.region-update.lock').open('a') as lock:
        fcntl.flock(lock, fcntl.LOCK_EX)
        if destination.exists():
            raise ValueError('map_id already exists')
        hashes = fingerprint(source)
        with tempfile.TemporaryDirectory(prefix='.region-', dir=work_root) as temporary:
            work = Path(temporary)
            original = work/'original'; original.mkdir()
            for name in GRAPH_FILES:
                shutil.copy2(source/name, original/name)
            before = inspect_graph(original, resolution)
            baseline_nodes = {n['id']: n for n in map(json.loads, (original/'nodes.jsonl').read_text().splitlines())}
            output = work/'output'; output.mkdir()
            command = [tool, '--prepare', str(original/'posegraph'), str(output), *map(str, bounds), str(resolution)]
            if polygon is not None:
                polygon_file = work/'polygon.txt'
                polygon_file.write_text(''.join(f'{x:.17g} {y:.17g}\n' for x,y in polygon))
                command += ['--polygon', str(polygon_file)]
            proc = subprocess.run(command, capture_output=True, text=True, timeout=180)
            if proc.returncode:
                raise ValueError('region edit failed: '+proc.stderr[-1000:])
            verified = subprocess.run([tool, '--verify-pair', str(output/'posegraph')],
                capture_output=True, text=True, timeout=120)
            if verified.returncode:
                raise ValueError('edited Mapper/Dataset verification failed: '+verified.stderr[-1000:])
            after = inspect_graph(output, resolution)
            native = json.loads((output/'region-native.json').read_text())
            if native.get('policy') != 'defer_empty_scans_v3':
                raise ValueError('region tool is outdated; rebuild slam_region_tool')
            empty_node_ids = validate_prepared_graph(baseline_nodes, output, before, after, native)
            if fingerprint(source) != hashes:
                raise ValueError('source graph changed while preparing update')
            native = json.loads((output/'region-native.json').read_text())
            manifest = dict(schema=1, source_map_id=base_map_id, map_id=map_id if _destination_root is None else "",
                temporary=_destination_root is not None,
                created_at=time.time(), bounds=bounds, margin_m=resolution,
                source_sha256=hashes, source_graph=before, prepared_graph=after,
                policy='defer_empty_scans_v3', pending_cleanup=True, empty_node_ids=empty_node_ids,
                prepared_node_ids=sorted(baseline_nodes), native=native, native_pair_verified=True,
                start_requirement='initialize in retained observed space; do not start in the cleared region')
            if polygon is not None:
                manifest['polygon'] = polygon
            (output/'local-update.json').write_text(json.dumps(manifest, indent=2))
            for name in ('sensor.json',):
                if (source/name).is_file():
                    shutil.copy2(source/name, output/name)
            meta.update(map_id=map_id if _destination_root is None else '', engine='slam_toolbox', source_map_id=base_map_id,
                local_update=True, note='Local rebuild branch; start in retained observed space')
            (output/'meta.yaml').write_text(yaml.safe_dump(meta, sort_keys=False))
            for path in output.iterdir():
                if path.is_file():
                    with path.open('rb') as stream:
                        os.fsync(stream.fileno())
            descriptor = os.open(output, os.O_RDONLY|os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
            if destination.exists():
                raise ValueError('map_id already exists')
            os.rename(output, destination)
            descriptor = os.open(work_root, os.O_RDONLY|os.O_DIRECTORY)
            try:
                os.fsync(descriptor)
            finally:
                os.close(descriptor)
    return dict(ok=True, map_id=map_id, base_map_id=base_map_id,
        artifact_path=str(destination), local_update=manifest,
        detail='Local rebuild branch prepared; initialize mapping in retained observed space')

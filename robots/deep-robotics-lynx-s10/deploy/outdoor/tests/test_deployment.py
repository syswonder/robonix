"""Check the dependencies and configuration of the current outdoor manifest without connecting to hardware."""

import copy
import os
from pathlib import Path

import yaml

ROOT = Path(__file__).resolve().parents[1]
WORKSPACE = ROOT.parents[3]


def entries():
    manifest = yaml.safe_load((ROOT / "robonix_manifest.yaml").read_text())
    return {item["name"]: item for section in ("primitive", "service")
            for item in manifest[section]}


def test_deployment_paths_resolve(monkeypatch):
    monkeypatch.setenv("OUTDOOR_DEPLOY_ROOT", str(ROOT))
    monkeypatch.setenv("OUTDOOR_PACKAGES_ROOT", str(WORKSPACE))
    monkeypatch.setenv("ROBONIX_SOURCE_PATH", str(WORKSPACE))
    for item in entries().values():
        folder = Path(os.path.expandvars(item["path"]))
        folder = folder if folder.is_absolute() else ROOT / folder
        assert folder.is_dir(), folder
        manifest = folder / item.get("manifest", "package_manifest.yaml")
        assert manifest.is_file(), manifest
    soma = yaml.safe_load((ROOT / "config/soma.yaml").read_text())
    assert (ROOT / "config" / soma["urdf"]["path"]).is_file()
    assert (ROOT / "scripts/prepare_chassis.py").is_file()
    assert (ROOT / "scripts/build_scene_bindings.sh").is_file()


def test_deployment_passes_service_validators():
    from localization_outdoor.configuration import validate as localization_config
    from outdoor_nav.configuration import validate as navigation_config
    from wit_imu.driver import parse_config as imu_config

    items = entries()
    localization_config(items["localization_outdoor"]["config"])
    imu_config(items["wit_imu"]["config"])
    nav = copy.deepcopy(items["outdoor_execution"]["config"])
    nav["params_file"] = str(ROOT / "config/outdoor_nav2.yaml")
    policy = navigation_config(nav)['policy']
    assert policy['replan_hz'] == 2.0
    assert (policy['flat_speed_mps'], policy['stairs_speed_mps']) == (.8, .5)


def test_same_chassis_for_mapping_navigation_and_manual_actions():
    items = entries()
    mapping = items['outdoor_mapping']['config']['gait']
    nav = items['outdoor_execution']['config']
    scene = items['scene']['config']['outdoor_navigation']
    assert mapping['contract'] == 'robonix/primitive/chassis/status'
    assert mapping['provider_id'] == nav['provider_ids']['chassis'] == scene['chassis_provider_id']
    assert 'chassis' not in nav['topic_remap'] and 'chassis_script_path' not in scene
    assert not {'topic', 'msg_type', 'field', 'code_map'}.intersection(mapping)


def test_shared_values_follow_one_manifest_source():
    text = (ROOT / 'robonix_manifest.yaml').read_text()
    for key, value in [('linear_ceiling', .83), ('angular_ceiling', .33)]:
        import re
        modified, count = re.subn('&' + key + r' [0-9.]+', f'&{key} {value}', text)
        assert count == 1
        doc = yaml.safe_load(modified)
        items = {i['name']: i['config'] for i in doc['primitive'] + doc['service']}
        field = 'max_speed_mps' if key == 'linear_ceiling' else 'max_angular_speed_rps'
        assert items['lynx_chassis'][field] == items['outdoor_execution']['policy'][field] == value
        assert items['localization_outdoor']['origin'] == items['outdoor_mapping']['origin_wgs84']
        for name in ('fixed_arrival_m', 'float_arrival_m'):
            assert items['scene']['outdoor_navigation']['policy'][name] == items['outdoor_execution']['policy'][name]


def test_effective_nav2_reads_policy_limits(tmp_path):
    import json
    import launch
    import runpy
    from outdoor_nav.configuration import validate
    config = entries()['outdoor_execution']['config']
    config['params_file'] = str(ROOT / 'config/outdoor_nav2.yaml')
    config['run_dir'] = str(tmp_path)
    config['policy'].update(max_speed_mps=.83, max_angular_speed_rps=.33, stairs_speed_mps=.18,
                            gait_boundary_tolerance_m=.30)
    runtime = tmp_path / 'runtime.json'
    runtime.write_text(json.dumps(validate(config)))
    ctx = launch.LaunchContext()
    ctx.launch_configurations['runtime'] = str(runtime)
    runpy.run_path(str(WORKSPACE / 'services/navigation_outdoor/outdoor_nav/service.launch.py'))['nodes'](ctx)
    p = yaml.safe_load((tmp_path / 'effective_nav2.yaml').read_text())
    controllers = p['controller_server']['ros__parameters']
    flat = controllers['FollowPath']
    assert flat['max_vel_x'] == flat['max_speed_xy'] == .83
    assert flat['plugin'] == 'dwb_core::DWBLocalPlanner'
    assert flat['max_vel_theta'] == .33
    assert flat['xy_goal_tolerance'] == flat['RotateToGoal.xy_goal_tolerance'] == .15
    assert controllers['goal_checker']['xy_goal_tolerance'] == .5
    assert controllers['StairsFollowPath']['desired_linear_vel'] == .18
    assert p['velocity_smoother']['ros__parameters']['max_velocity'] == [.83, 0., .33]

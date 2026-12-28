#!/usr/bin/env python3
"""Attach Robonix Client to an already running outdoor deployment, without issuing tasks."""
import argparse
import json
import os
from pathlib import Path
import signal
import socket
import subprocess
import time
from urllib.request import urlopen

OUTDOOR = Path(__file__).resolve().parents[1]
ROOT = OUTDOOR.parents[3]
ROBONIX = ROOT
CLIENT = Path(os.environ.get('ROBONIX_CLIENT_ROOT', ROOT.parent / 'robonix-client')) / '.venv/bin/robonix-client'
GATEWAY = ROBONIX / 'services/client_gateway'
HOST = '127.0.0.1'


def get(port, path):
    with urlopen(f'http://{HOST}:{port}{path}', timeout=3) as response:
        return json.load(response)


def main():
    parser = argparse.ArgumentParser(description=__doc__)
    mode = parser.add_mutually_exclusive_group()
    mode.add_argument('--chat', action='store_true', help='Enable live Pilot with operator-supplied model')
    mode.add_argument('--simulation', action='store_true', help='Use only mock-demo and scripted test model')
    args = parser.parse_args()
    chat = args.chat or args.simulation
    import yaml
    manifest = yaml.safe_load((OUTDOOR / 'robonix_manifest.yaml').read_text())
    port_file = OUTDOOR / 'run/scene.port'
    scene = 50118 if args.simulation else int(port_file.read_text() if port_file.exists() else 50108)
    atlas = 51651 if args.simulation else int(manifest['system']['atlas']['listen'].rsplit(':', 1)[1])
    endpoint = f'{HOST}:{atlas}'
    work = OUTDOOR / 'run' / ('client-sim' if args.simulation else 'client')
    work.mkdir(parents=True, exist_ok=True, mode=0o700)
    model = {}
    if args.simulation:
        if not get(19890, '/state').get('simulated') or get(scene, '/api/outdoor/state')['binding']['map_id'] != 'mock-demo':
            raise SystemExit('Expected the isolated mock-demo simulation')
        model = dict(UPSTREAM='http://127.0.0.1:18080/v1', API_KEY='simulation', MODEL='fake-vlm')
    elif args.chat:
        private = OUTDOOR / 'config/secrets.json.pilot'
        if private.exists():
            if private.is_symlink() or private.stat().st_mode & 0o077 or private.stat().st_uid != os.getuid():
                raise SystemExit('Pilot config must be owner-only (chmod 600)')
            model = json.loads(private.read_text())
            if set(model) != {'UPSTREAM', 'MODEL', 'API_KEY'}:
                raise SystemExit('Invalid Pilot config keys')
        else:
            for name in ('UPSTREAM', 'MODEL', 'API_KEY'):
                model[name] = os.getenv('ROBONIX_VLM_' + name) or os.getenv('VLM_BASE_URL' if name == 'UPSTREAM' else 'VLM_' + name)
        if not all(isinstance(v, str) and v.strip() for v in model.values()):
            raise SystemExit('Missing Pilot configuration; omit --chat for Studio only')
    with socket.create_connection((HOST, atlas), timeout=3):
        pass
    get(scene, '/api/outdoor/state')
    ports = [7860, 7870] + ([50061, 50062, 50071, 50081] if chat else [])
    for port in ports + ([18080] if args.simulation else []):
        with socket.socket() as sock:
            sock.setsockopt(socket.SOL_SOCKET, socket.SO_REUSEADDR, 1)
            sock.bind((HOST, port))
    base = {k: os.environ[k] for k in ('HOME', 'USER', 'PATH', 'LANG', 'SSL_CERT_FILE') if k in os.environ}
    base.update(ROBONIX_ATLAS=endpoint, ROBONIX_ATLAS_ENDPOINT=endpoint, ROBONIX_DATA_DIR=str(work),
                ROBONIX_CLIENT_SETTINGS=str(work / 'settings.yaml'), ROBONIX_CLIENT_REVERSE_AUDIO='0')
    children = []

    def start(label, cmd, **env):
        with (work / (label + '.log')).open('ab') as log:
            child = subprocess.Popen(cmd, cwd=work, env={**base, **env}, stdout=log,
                                     stderr=subprocess.STDOUT, start_new_session=True)
        children.append((label, child))

    def check():
        for label, child in children:
            if child.poll() is not None:
                raise SystemExit(f'{label} exited: see {work}/{label}.log')

    def stop(*_):
        raise KeyboardInterrupt

    signal.signal(signal.SIGTERM, stop)
    try:
        if args.simulation:
            start('model', ['/usr/bin/python3', ROBONIX / 'testing/fake_vlm/server.py', '--scenarios',
                            OUTDOOR / 'tests/client_scenario', '--port', '18080'])
        if chat:
            for name, port in [('executor', 50061), ('pilot', 50071), ('liaison', 50081)]:
                env = {'ROBONIX_VLM_' + k: v for k, v in model.items()} if name == 'pilot' else {}
                start(name, [ROBONIX / 'target/debug' / ('robonix-' + name), '--listen', f'{HOST}:{port}',
                             '--atlas', endpoint], **env)
        # No Gateway velocity or bounded movement permissions. Scene can still submit navigation.
        config = work / 'gateway.json'
        config.write_text(json.dumps({'host': HOST, 'fixed_links': [dict(owner_id='scene', name='outdoor',
            title='Simulation Scene' if args.simulation else 'Outdoor Scene', upstream_url=f'http://{HOST}:{scene}/',
            direct_url=f'http://{HOST}:{scene}/outdoor')]}))
        start('gateway', ['bash', '-ec', 'source /opt/ros/humble/setup.bash; exec bash "$@"',
                          'gateway', GATEWAY / 'scripts/start.sh', '--standalone-config', config],
              ROS_DOMAIN_ID='176' if args.simulation else '80', ROS_LOCALHOST_ONLY='1' if args.simulation else '0')
        start('client', [CLIENT, '--host', HOST, '--robot-host', HOST, '--atlas-port', str(atlas),
                         '--gateway-url', f'http://{HOST}:7870'])
        deadline = time.monotonic() + 40
        while time.monotonic() < deadline:
            check()
            try:
                get(7870, '/api/v1/health')
                if get(7860, '/api/defaults')['atlasEndpoint'] != endpoint:
                    raise SystemExit('Client Atlas mismatch')
                system = get(7860, '/api/system?atlas=' + endpoint)
                active = {p['id'] for p in system['providers'] if p['state'] == 'ACTIVE'}
                if not chat or {'pilot', 'executor', 'liaison', 'outdoor_execution'} <= active:
                    break
            except OSError:
                pass
            time.sleep(.5)
        else:
            raise SystemExit(f'Client startup timed out: see {work}')
        mode = 'SIMULATION: scripted' if args.simulation else ('LIVE: Studio + Chat' if chat else 'LIVE: Studio only')
        print(f'{mode} | http://{HOST}:7860/ | Atlas {endpoint} | logs: {work}', flush=True)
        while True:
            time.sleep(1)
            check()
    except KeyboardInterrupt:
        pass
    finally:
        for _, child in reversed(children):
            if child.poll() is None:
                child.terminate()
        for _, child in children:
            try:
                child.wait(timeout=8)
            except subprocess.TimeoutExpired:
                child.kill()
                child.wait()


if __name__ == '__main__':
    main()

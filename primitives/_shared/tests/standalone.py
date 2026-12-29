# SPDX-License-Identifier: MulanPSL-2.0
"""Run one built primitive through Atlas and Soma with a simulated device."""
import json
import os
from pathlib import Path
import runpy
import shlex
import shutil
import signal
import socket
import subprocess
import sys
import tempfile
import time
from types import SimpleNamespace

import pytest
import yaml

ROOT = Path(__file__).resolve().parents[3]
KIND = sys.argv[1]
PACKAGE = ROOT / "primitives" / KIND / {"arm": "dobot_nova", "gripper": "dh_pgi"}[KIND]
INSTANCE = f"independent_{KIND}"
sys.path.insert(0, str(PACKAGE / "rbnx-build/codegen/proto_gen"))


def simulate():
    sys.path[:0] = [str(PACKAGE), str(PACKAGE / "tests")]
    if KIND == "arm":
        import dobot_nova.hardware
        import handeye.robot
        from simulated_dobot import Controller

        device = Controller()
        sdk = SimpleNamespace(DobotRobot=lambda *args, **kwargs: device,
                              CoordinateType=SimpleNamespace(CARTESIAN=1))
        handeye.robot._load_sdk = lambda path: sdk
        clock = SimpleNamespace(monotonic=lambda: device.now, sleep=device.tick)
        handeye.robot.time = dobot_nova.hardware.time = clock
        runpy.run_module("dobot_nova.driver", run_name="__main__")
    else:
        import dh_pgi.hardware
        from simulated_pgi import Port

        port = Port()
        port.registers[0x0200] = 0
        dh_pgi.hardware.serial.Serial = lambda *args, **kwargs: port
        runpy.run_module("dh_pgi.driver", run_name="__main__")


def deployment(directory):
    package = directory / PACKAGE.name
    (package / "scripts").mkdir(parents=True)
    for name in ("package_manifest.yaml", "CAPABILITY.md", "config.spec"):
        shutil.copyfile(PACKAGE / name, package / name)
    for name in ("capabilities", "rbnx-build"):
        (package / name).symlink_to(PACKAGE / name)
    # Only the temporary package can launch the simulated driver.
    command = shlex.join([sys.executable, "-B", str(Path(__file__).resolve()), KIND, "simulate"])
    (package / "scripts/start.sh").write_text(f"exec {command}\n")

    installation = directory / "installation.json"
    config = dict(calibration_config=str(installation), operation_dir=str(directory),
                  require_task_owner=False, motion_enabled=True)
    if KIND == "arm":
        settings = {
            "robot": {"host": "offline.invalid"},
            "motion": {"enabled": True, "speed_mm_s": 50,
                       "workspace_min_mm": [220, -90, -90], "workspace_max_mm": [630, 0, 620]},
            "tcp": {"flange_to_tcp_mm_deg": [0, 0, 174, 0, 0, 0], "measured_and_verified": True},
        }
    else:
        config["serial_port"] = str(directory / "simulated-port")
        config["enable_opening"] = True
        settings = {"motion_enabled": True, "max_travel_raw": 500}
    installation.write_text(json.dumps(settings))
    installation.chmod(0o600)
    manifest = dict(manifestVersion=1, name="independent",
                    primitive=[dict(name=INSTANCE, path=str(package), config=config)])
    (directory / "robonix_manifest.yaml").write_text(yaml.safe_dump(manifest))

    entries = yaml.safe_load((package / "package_manifest.yaml").read_text())["capabilities"]
    exports = dict(provider_id=INSTANCE, capabilities=[dict(path=e["name"]) for e in entries])
    base = dict(id="base", type="base", urdf_link="base_link", exports=[exports])
    body = dict(urdf=dict(path="./test.urdf", root_link="base_link", model_name="independent"),
                robot=dict(id="independent", display_name="Independent", family="manipulator",
                           root_part="base", exports=[], components=[base]))
    (directory / "test.urdf").write_text('<robot name="independent"><link name="base_link"/></robot>')
    (directory / "soma.yaml").write_text(yaml.safe_dump(body))


def address():
    with socket.socket() as sock:
        sock.bind(("127.0.0.1", 0))
        return f"127.0.0.1:{sock.getsockname()[1]}"


def call(name, request=None, *, stream=False):
    from robonix_api import ATLAS, Transport

    contract = f"robonix/primitive/{KIND}/{name}"
    cap = ATLAS.find_unique_capability(contract_id=contract, transport=Transport.GRPC)
    assert cap.provider_id == INSTANCE
    with ATLAS.connect_channel(consumer_id="standalone_client", provider_id=INSTANCE,
                               contract_id=contract, transport=Transport.GRPC) as channel:
        result = channel.call({} if request is None else request, timeout=4)
        return next(result) if stream else result


def check_arm():
    assert call("dobot_nova/status", {"after_sequence": -1}).session_id
    assert len(call("joint_states", stream=True).position) == 6
    assert call("end_pose", stream=True).position.z == pytest.approx(.086)
    pose = {"position": {"x": .6, "y": -.02, "z": .086}, "orientation": {"x": 1}}
    call("pos_command", [pose])
    assert call("end_pose", stream=True).position.x == pytest.approx(.6)


def check_gripper():
    sample = call("dh_pgi/status")
    assert sample.hand.initialization_raw == 0
    assert call("dh_pgi/prepare", {"session_id": sample.session_id}).ok
    assert call("dh_pgi/status").hand.initialization_raw == 1
    assert call("info").ok and call("get_state").ok
    assert call("state", stream=True).opening_width_m == pytest.approx(.040)
    assert call("move", {"opening_width_m": 0., "relative_speed": 0}).ok
    assert call("dh_pgi/status").hand.position_raw == 0
    assert not call("move", {"opening_width_m": .04008, "relative_speed": 0}).ok
    assert call("move", {"opening_width_m": .040, "relative_speed": 0}).ok
    assert call("dh_pgi/status").hand.position_raw == 500


def run(directory):
    deployment(directory)
    atlas = address()
    os.environ["ROBONIX_ATLAS"] = atlas
    from robonix_api import ATLAS, LifecycleState

    processes = []
    try:
        for program, endpoint, args in [
            ("robonix-atlas", atlas, ["--capabilities", f"{ROOT}/capabilities,{PACKAGE}/capabilities"]),
            ("robonix-soma", address(), ["--atlas", atlas,
                                        "--robot-yaml", str(directory / "soma.yaml"),
                                        "--deployment-manifest", str(directory / "robonix_manifest.yaml")]),
        ]:
            process = subprocess.Popen([program, "--listen", endpoint, *args], cwd=directory,
                                       start_new_session=True)
            processes.append(process)
            deadline = time.monotonic() + 18
            while True:
                if process.poll() is not None or time.monotonic() > deadline:
                    raise RuntimeError(f"{program} failed to start")
                try:
                    with socket.create_connection(("127.0.0.1", int(endpoint.split(":")[1])), timeout=.3):
                        break
                except OSError:
                    time.sleep(.05)
        while True:
            providers = ATLAS.query_primitives()
            if len(providers) == 1 and providers[0].state == LifecycleState.ACTIVE:
                assert providers[0].id == INSTANCE
                break
            if process.poll() is not None or time.monotonic() > deadline:
                raise RuntimeError("Soma did not activate the standalone primitive")
            time.sleep(.05)
        ATLAS.register_service("standalone_client", "robonix/service")
        if KIND == "arm":
            check_arm()
        else:
            check_gripper()
        print(f"{INSTANCE} passed", flush=True)
    except Exception:
        for path in directory.rglob("*.log"):
            print(path.name, path.read_text(errors="replace")[-1400:], file=sys.stderr)
        raise
    finally:
        for process in reversed(processes):
            if process.poll() is None:
                process.send_signal(signal.SIGINT)
                try:
                    process.wait(timeout=8)
                except subprocess.TimeoutExpired:
                    os.killpg(process.pid, signal.SIGKILL)
                    process.wait()


if __name__ == "__main__":
    if sys.argv[2:] == ["simulate"]:
        simulate()
    else:
        with tempfile.TemporaryDirectory() as work:
            run(Path(work))

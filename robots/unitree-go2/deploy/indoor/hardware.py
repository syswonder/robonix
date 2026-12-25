"""Own one foreground corrected-sensor chain and the local Robonix session.

The foreground command never arms. Stop consumers before taking away their
corrected observations. Children get independent process groups for teardown.
"""

import os
import signal
import subprocess
import time
from pathlib import Path

import yaml

from indoor_session import shutdown_boot

ROOT = Path(__file__).resolve().parents[2]


def run_session(manifest, calibration, session):
    chain = ROOT / "deploy/time-sync"
    worker = (
        ROOT
        / "primitives/go2_motion_state_relay/.build/ros/install/go2_motion_state_relay/lib/go2_motion_state_relay/workstation_motion_state_relay"
    )
    profile = yaml.safe_load(manifest.read_text())
    supervised = next(
        p["config"]["allow_motion"] for p in profile["primitive"] if p["name"] == "go2_chassis"
    )
    children = []
    logs = []
    running = True
    boot = None

    def stop(*_):
        nonlocal running
        running = False

    signal.signal(signal.SIGTERM, stop)
    signal.signal(signal.SIGINT, stop)
    signal.signal(signal.SIGHUP, stop)

    def launch(name, argv):
        if not running:
            raise InterruptedError()
        out = open(session / f"{name}.log", "w")
        logs.append(out)
        print("Starting", name, flush=True)
        child = subprocess.Popen(argv, stdout=out, stderr=subprocess.STDOUT, start_new_session=True)
        children.append((name, child))
        return child

    def healthy():
        for name, child in children:
            if child.poll() is not None:
                raise RuntimeError(
                    f"{name} exited with {child.returncode}; see {session}/{name}.log"
                )
            fault = session / f"{name}-fault.json"
            if fault.exists() and fault.stat().st_size:
                raise RuntimeError(f"{name} reported a fault; see {fault}")

    def ready(name):
        # This follows the established chain's READY evidence. No new fixed
        # stabilization wait or additional readiness rule is introduced.
        while running and not (session / f"{name}-ready.json").exists():
            healthy()
            time.sleep(0.1)
        if not running:
            raise InterruptedError()
        healthy()

    common = ["--approval-file", str(calibration)]

    def status_args(name):
        return [
            "--ready-file",
            str(session / f"{name}-ready.json"),
            "--fault-file",
            str(session / f"{name}-fault.json"),
        ]

    python = os.environ["MAPPING_NATIVE_PYTHON"]
    try:
        launch(
            "identity",
            [
                python,
                str(chain / "workstation_nomotion_identity_monitor.py"),
                *common,
                *status_args("identity"),
            ],
        )
        ready("identity")
        stamp = launch(
            "stamp",
            [
                python,
                str(chain / "workstation_nomotion_stamp_node.py"),
                "--mode",
                "affine",
                "--profile",
                "motion",
                *common,
                *status_args("stamp"),
            ],
        )
        ready("stamp")
        launch(
            "state",
            [
                python,
                str(chain / "workstation_motion_state_relay.py"),
                *common,
                "--stamp-ready-file",
                str(session / "stamp-ready.json"),
                "--worker-binary",
                str(worker),
                *status_args("state"),
            ],
        )
        ready("state")
        identity = children[0][1]
        cloud_script = chain / "workstation_nomotion_cloud_relay.py"
        launch(
            "cloud",
            [
                python,
                str(cloud_script),
                "--profile",
                "motion",
                *common,
                "--stamp-ready-file",
                str(session / "stamp-ready.json"),
                "--stamp-fault-file",
                str(session / "stamp-fault.json"),
                "--identity-fault-file",
                str(session / "identity-fault.json"),
                "--stamp-pid",
                str(stamp.pid),
                "--identity-pid",
                str(identity.pid),
                *status_args("cloud"),
            ],
        )
        ready("cloud")
        boot = launch("rbnx", ["rbnx", "boot", "--no-update-check", "-v", "-f", str(manifest)])
        print(
            "Mapping UI when ready: http://127.0.0.1:8091 — chassis "
            + ("supervised, starts DISARMED" if supervised else "passive"),
            flush=True,
        )
        while running:
            healthy()
            time.sleep(0.2)
    except InterruptedError:
        pass
    finally:
        # Stop the consumers before removing their corrected observations.
        try:
            if boot is not None:
                shutdown_boot(boot, manifest)
        except subprocess.CalledProcessError as exc:
            print(f"Indoor shutdown failed: {exc}. See {session}/shutdown.log", flush=True)
        except subprocess.TimeoutExpired:
            print("rbnx shutdown timed out; terminating owned process groups", flush=True)
        except OSError as exc:
            print(f"rbnx shutdown unavailable: {exc}; terminating owned process groups", flush=True)
        for name, child in reversed(children):
            if child is boot and child.poll() is not None:
                continue
            # A failed group leader can leave its worker alive. The process
            # group was created by us, so clean it up even if the leader exited.
            try:
                os.killpg(child.pid, signal.SIGTERM)
            except ProcessLookupError:
                pass
            try:
                child.wait(timeout=10)
            except subprocess.TimeoutExpired:
                try:
                    os.killpg(child.pid, signal.SIGKILL)
                except ProcessLookupError:
                    pass
                child.wait(timeout=3)
        for out in logs:
            out.close()


if __name__ == "__main__":
    run_session(Path.cwd() / "robonix_manifest.yaml", Path("/tmp/current-go2.json"), Path.cwd())

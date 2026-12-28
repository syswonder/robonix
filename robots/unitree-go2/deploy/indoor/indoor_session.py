"""Shut down one private indoor deployment before stopping its sensor relays."""

import subprocess
from pathlib import Path


def shutdown_boot(boot, manifest):
    """Give the foreground owner the first and only normal teardown request."""
    manifest = Path(manifest).resolve()
    state = manifest.parent / "rbnx-boot/state.json"
    # Both SIGTERM and 'rbnx shutdown' tear down the same process groups.
    # A second teardown can encounter already-exited workers and report a
    # spurious boot-ID mismatch. Let boot reap its own children first.
    if boot.poll() is None:
        boot.terminate()
        try:
            boot.wait(timeout=90)
        except subprocess.TimeoutExpired:
            # Stop only the supervisor we spawned before the state-based
            # fallback. Never run two concurrent teardown owners.
            boot.kill()
            boot.wait(timeout=5)

    with (manifest.parent / "shutdown.log").open("a") as log:
        print(f"rbnx boot pid={boot.pid} exit={boot.returncode}", file=log, flush=True)
        if state.exists():
            subprocess.run(
                ["rbnx", "shutdown", "-f", str(manifest)],
                stdout=log,
                stderr=subprocess.STDOUT,
                timeout=90,
                check=True,
            )
        if boot.returncode:
            raise subprocess.CalledProcessError(boot.returncode, boot.args)

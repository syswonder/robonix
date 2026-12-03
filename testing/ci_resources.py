#!/usr/bin/env python3
# SPDX-License-Identifier: MulanPSL-2.0
"""Recover only the Webots resources recorded by this runner and repository."""

import fcntl
import hashlib
import os
from pathlib import Path
import re
import subprocess
import sys
import time


RUN_KEY_PATTERN = re.compile(r"[0-9]+-[0-9]+-(?:cg|dm)")


def validate_key(key):
    if not RUN_KEY_PATTERN.fullmatch(key):
        raise RuntimeError(f"invalid CI run key: {key!r}; refusing cleanup")
    return key


def docker(*args, timeout=10):
    try:
        return subprocess.run(
            ["docker", *args], check=True, capture_output=True, text=True,
            timeout=timeout,
        ).stdout.strip()
    except (subprocess.CalledProcessError, subprocess.TimeoutExpired) as exc:
        raise RuntimeError(f"docker {' '.join(args)} failed: {exc}; inspect runner resources") from exc


def container_command(command, *args):
    try:
        return command(*args)
    except RuntimeError:
        # Auto-remove containers can disappear between listing and inspection.
        ids = command("ps", "--all", "--no-trunc", "--format", "{{.ID}}").splitlines()
        if args[-1] in ids:
            raise
        return None


def cleanup(key):
    validate_key(key)
    prefix = f"ci-{key}-"
    containers = []
    for line in docker("ps", "--all", "--no-trunc", "--format", "{{.ID}} {{.Names}}").splitlines():
        cid, name = line.split(maxsplit=1)
        if name.startswith(prefix):
            containers.append(cid)
    deadline = time.monotonic() + 40

    def before_deadline(*args):
        remaining = deadline - time.monotonic()
        if remaining <= 0:
            raise RuntimeError(f"containers did not stop after TERM for {key}; inspect them manually")
        return docker(*args, timeout=min(10, remaining))

    def running(cid):
        state = container_command(before_deadline, "inspect", "--format", "{{.State.Running}} {{.State.Paused}}", cid)
        if state not in (None, "false false", "true false"):
            raise RuntimeError(f"container {cid} has unsafe state {state!r}; inspect it manually")
        return state == "true false"

    pending = []
    for cid in containers:
        if running(cid):
            container_command(before_deadline, "kill", "--signal=TERM", cid)
            pending.append(cid)
    while pending:
        pending = [cid for cid in pending if running(cid)]
        if pending:
            time.sleep(min(1, max(0, deadline - time.monotonic())))
    for cid in containers:
        # Without --force, Docker refuses removal if a container restarted.
        container_command(docker, "rm", cid)
    for resource in ("volume", "network"):
        for name in docker(resource, "ls", "--format", "{{.Name}}").splitlines():
            if name.startswith(f"ci-{key}_"):
                docker(resource, "rm", name)


def run(action):
    key = validate_key(os.environ["RUN_KEY"])
    work = Path(os.environ["RUNNER_TEMP"]).resolve().parent
    if work.name != "_work":
        raise RuntimeError(f"unexpected runner work directory: {work}; refusing cleanup")
    runner = os.environ["RUNNER_NAME"]
    repository = os.environ["GITHUB_REPOSITORY"]
    if not runner or not repository:
        raise RuntimeError("runner and repository must be set; refusing cleanup")
    scope = hashlib.sha256(f"{runner}\0{repository}".encode()).hexdigest()
    directory = work / ".robonix-ci" / scope
    directory.mkdir(mode=0o700, parents=True, exist_ok=True)
    ledger = directory / "run-key"
    if ledger.is_symlink():
        raise RuntimeError(f"unexpected ledger symlink: {ledger}; inspect it manually")
    with (directory / "lock").open("a") as lock:
        try:
            fcntl.flock(lock, fcntl.LOCK_EX | fcntl.LOCK_NB)
        except BlockingIOError as exc:
            raise RuntimeError("another cleanup owns this runner ledger; wait for it to finish") from exc
        previous = validate_key(ledger.read_text().strip()) if ledger.exists() else None
        if action == "end":
            if previous is None:
                return
            if previous != key:
                raise RuntimeError(f"ledger still belongs to run {previous}; refusing cleanup for {key}")
        if previous is not None:
            cleanup(previous)
        if action == "begin":
            temporary = directory / "run-key.tmp"
            temporary.write_text(key + "\n")
            temporary.replace(ledger)
            print(f"recorded CI resources for {key} in {ledger}")
        elif previous is not None:
            ledger.unlink()


if __name__ == "__main__":
    if len(sys.argv) != 2 or sys.argv[1] not in ("begin", "end"):
        sys.exit("usage: ci_resources.py begin|end")
    try:
        run(sys.argv[1])
    except (KeyError, OSError, RuntimeError) as exc:
        sys.exit(f"::error::CI cleanup failed: {exc}; ledger retained for recovery")

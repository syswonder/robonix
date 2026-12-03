# SPDX-License-Identifier: MulanPSL-2.0
"""Wait for an unused runner GPU without inspecting other tenants' identities."""

from collections import Counter
import csv
import os
from pathlib import Path
import subprocess
import time


def query(option):
    result = subprocess.run(
        ["timeout", "5", "nvidia-smi", option, "--format=csv,noheader,nounits"],
        capture_output=True, text=True, check=True,
    )
    return list(csv.reader(result.stdout.splitlines(), skipinitialspace=True))


def candidates():
    configured = (os.environ.get("ROBONIX_CI_GPU_IDS_VAR")
                  or os.environ.get("ROBONIX_CI_GPU_IDS")
                  or os.environ.get("ROBONIX_CI_GPU_ID_VAR")
                  or os.environ.get("ROBONIX_CI_GPU_ID", ""))
    allowed = None
    if configured:
        values = [value.strip() for value in configured.split(",")]
        if any(not value.isascii() or not value.isdecimal() for value in values):
            raise ValueError("GPU allowlist must contain comma-separated numeric indices")
        allowed = set(values)
    requested = os.environ.get("ROBONIX_CI_GPU_ID_INPUT", "")
    if requested:
        if not requested.isascii() or not requested.isdecimal():
            raise ValueError("gpu_id must be a numeric index")
        if allowed is not None and requested not in allowed:
            raise ValueError("gpu_id is outside the GPU allowlist")
        allowed = {requested}
    return allowed


def wait(allowed, chosen, deadline, minimum_free):
    while time.monotonic() < deadline:
        try:
            rows = query("--query-gpu=index,uuid,memory.free,memory.used")
            gpus = {}
            for index, uuid, free, used in rows:
                if not index.isdecimal() or not uuid.startswith("GPU-"):
                    raise ValueError("invalid GPU inventory")
                gpus[index] = (uuid, int(free), int(used))
            apps = query("--query-compute-apps=gpu_uuid")
            if any(len(row) != 1 or row[0] not in {gpu[0] for gpu in gpus.values()}
                   for row in apps):
                raise ValueError("invalid compute inventory")
            counts = Counter(row[0] for row in apps)
            available = []
            status = []
            for index, (uuid, free, used) in gpus.items():
                if allowed is not None and index not in allowed:
                    continue
                if chosen is not None and (index, uuid) != chosen:
                    continue
                ready = counts[uuid] == 0 and free >= minimum_free and used <= 512
                status.append(f"GPU {index}: {counts[uuid]} compute processes"
                              + (", capacity unavailable" if not ready and not counts[uuid] else ""))
                if ready:
                    available.append((index, uuid))
            print("; ".join(status) or "No matching GPU present", flush=True)
            if available and time.monotonic() < deadline:
                return available[0]
        except (subprocess.CalledProcessError, ValueError):
            # Driver errors can contain process details; never echo their output.
            print("GPU query unavailable; retrying without starting workloads", flush=True)
        time.sleep(min(60, max(0, deadline - time.monotonic())))
    raise TimeoutError("GPU wait reached the job's reserved suite/cleanup boundary")


def main():
    state = Path(os.environ["RUNNER_TEMP"]) / "robonix-ci-gpu"
    chosen = tuple(state.read_text().split()) if state.exists() else None
    # Leave two hours for suite execution and thirty minutes for cleanup/reporting.
    deadline = float(os.environ["ROBONIX_CI_JOB_STARTED"]) + 7050 * 60
    index, uuid = wait(candidates(), chosen, deadline,
                       int(os.environ.get("ROBONIX_CI_MIN_GPU_FREE_MIB", "4096")))
    state.write_text(f"{index} {uuid}\n")
    with open(os.environ["GITHUB_ENV"], "a") as output:
        for key, value in (("ROBONIX_CI_GPU_ID", index), ("ROBONIX_GPU_ID", index),
                           ("CUDA_VISIBLE_DEVICES", uuid), ("NVIDIA_VISIBLE_DEVICES", uuid)):
            output.write(f"{key}={value}\n")
    print(f"GPU {index} acquired", flush=True)


if __name__ == "__main__":
    main()

# SPDX-License-Identifier: MulanPSL-2.0
"""Nova5 wrist snapshot conventions shared by the camera and pick skill."""

import json

FRAME = "nova5_wrist_camera_optical"


def snapshot_metadata(session_id, config_hash, setup_hash):
    return (("x-robonix-arm-session", session_id),
            ("x-robonix-config-sha256", config_hash),
            ("x-robonix-setup-sha256", setup_hash))


def capture_metadata(sample):
    # Use the camera worker's measured pose, independent of RPC return latency.
    values = {key: sample[key] for key in ("T_base_flange", "capture_stability")}
    return ("x-robonix-wrist-sample-bin", json.dumps(values, allow_nan=False).encode())


def capture_sample(metadata):
    values = [data for key, data in metadata if key == "x-robonix-wrist-sample-bin"]
    if len(values) != 1:
        raise ValueError("Expected one measured pose for this wrist snapshot")
    return json.loads(values[0])

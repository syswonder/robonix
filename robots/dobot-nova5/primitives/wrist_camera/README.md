# Nova5 wrist camera

This deployment uses the RGB stream of an Orbbec Gemini 336L. The pick-and-return skill needs the original pixel grid and lens distortion for its hand-eye calculation. The shared Orbbec primitive provides JPEG previews and rectified RGB captures. The Nova5 primitive keeps the SDK acquisition in `nova5-support` and reuses the shared [Orbbec JPEG encoder](../../../../primitives/camera/orbbec/orbbec_camera/images.py) for Pilot.

## Build and test offline

Prepare the [build inputs](../../README.md#build-inputs), including cached dependencies for `nova5-support[camera]` and Pillow. Run these commands from the Robonix root. The camera needs no meshes or USB access for its tests.

```bash
pkg=robots/dobot-nova5/primitives/wrist_camera
rbnx validate "$pkg"
UV_OFFLINE=1 rbnx build -p "$pkg"
cd "$pkg"
rbnx-build/venv/bin/python -m pytest -q tests
```

The tests use synthetic frames, simulated feedback and local Unix sockets. The build generates a read-only client from the [Dobot Nova status contract](../../../../primitives/arm/dobot_nova/capabilities/primitive/arm/dobot_nova/status.v1.toml) and installs the [local Nova5 wrist library](../../python/nova5_wrist/). Rebuild both the camera and skill after changing the shared calibration or feedback checks. Set `NOVA5_PYTHON` to select a Python 3.12 interpreter.

## Calibration

Set `calibration_config` to the absolute path of the same JSON file used by the arm and skill. The file points to intrinsics, hand-eye and work-plane JSON files relative to its directory. Keep these installation files outside the repository. Run the file-only check from this package.

```bash
rbnx-build/venv/bin/python -m wrist_rgb.calibration /absolute/path/to/config.json
```

The check covers the measured board geometry, RGB profile, camera matrix, distortion, quality thresholds, rigid transform and plane. Each result must reference the preceding calibration file by SHA-256. Keep independent accuracy measurements in the [site acceptance record](../../README.md). Snapshots and box actions do not read a report file. Changing the calibration or configuration files requires reinitialization. A successful check does not verify the physical installation or authorize motion.

For previously recorded sessions, the installed `nova5-calibrate` commands `calibrate-intrinsics` and `calibrate-handeye` solve from saved images and `samples.json`. Use copies of the configuration, sessions and output files in a separate directory. The solvers overwrite their configured outputs. Replacing intrinsics invalidates hand-eye and plane results. Replacing hand-eye invalidates the plane.

Keep all installation and calibration JSON files under the runtime user or root, without group or other write access. Use regular files. The gRPC snapshot returns the observed arm session and the two calibration digests as trailing metadata (`x-robonix-arm-session`, `x-robonix-config-sha256` and `x-robonix-setup-sha256`). The private `x-robonix-wrist-sample-bin` trailer carries the measured `T_base_flange` and capture statistics from the same request as JSON bytes. The skill uses this pose for projection. Rebuild both packages together.

## Feedback and capture

Use `nova5_wrist_rgb` as the camera instance and set `arm_provider_id` to the arm instance (default `nova5_arm`). Atlas and the arm must both use `127.0.0.1:<port>` on the camera host, with ports from 1 to 65535. `ROBONIX_ATLAS` defaults to `127.0.0.1:50051`. The camera reads arm status only. Run a single camera instance for the calibrated serial.

Each request opens the calibrated camera, verifies its identity and profile, discards any queued images and reads one fresh RGB frame. The camera does not require a minimum frame count or a fixed settling period.

The worker uses the arm's normal idle check on the feedback received during the read. It rejects reported movement, faults, a busy arm or a changed session. Sequence numbers select the next batch of feedback. Gaps in the numbers and repeated or reversed device timestamps do not by themselves invalidate the image.

The worker waits for arm feedback covering the host's receipt of the image. It uses the measured User0/Tool0 flange transform to compute `T_base_camera = T_base_flange @ T_flange_camera` in millimetres. The host receipt time cannot establish the exact exposure time. The worker keeps the image and its checks in a private temporary directory until the request finishes. A worker that exceeds 35 seconds retains ownership until deactivation confirms its exit. See [CAPABILITY.md](CAPABILITY.md) for the image format.

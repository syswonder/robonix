# QMZS ARM7AIX full-robot deployment

This directory deploys the QMZS **fixed-base seven-axis robotic arm + LinkerHand O6 dexterous hand + Orbbec Gemini 336L RGB-D camera** in the Robonix monorepo. It was migrated from `robot-qmzs-arm7aix-rbnx`.

Under the Robonix specification, this directory only performs **assembly**: primitives, services, and skills are each packaged independently; this directory stores only the robot-specific manifest, URDF, configuration, and startup scripts.

- Catalog entry: `robonix.robot.qmzs.arm7aix` (https://packages.robonix.ai/robots/)
- Manifest entry point: `robonix_manifest.yaml` (the entry point for `rbnx boot`)
- Robot description: `soma.yaml`

## Hardware and platform

| Item             | Model / specification                                                                          |
| ---------------- | ---------------------------------------------------------------------------------------------- |
| Robotic arm      | ARM7AIX seven-axis, Damiao motors, U2CAN serial adapter (`/dev/ttyACM0`)                       |
| End effector     | LinkerHand O6 left hand (six-axis, five-finger), XCAN-USB -> SocketCAN `can2`, 1 Mbps          |
| Camera           | Orbbec Gemini 336L (fixed mount, 640x480@15 MJPG, same resolution as the hand-eye calibration) |
| Compute platform | Jetson Orin NX (aarch64), Ubuntu 22.04                                                         |
| Software         | ROS 2 Humble, `rmw_zenoh_cpp`, Robonix CLI (`rbnx`)                                            |

## Support matrix

| Item                                      | Status       | Validation date | Notes                                                                                                          |
| ----------------------------------------- | ------------ | --------------- | -------------------------------------------------------------------------------------------------------------- |
| Build (`./build.sh`)                      | Verified     | 2026-11-05      | All packages build successfully                                                                                |
| Unit tests                                | Verified     | 2026-11-05      | 9 tests passed                                                                                                 |
| Full-robot boot (all 8 packages launched) | Verified     | 2026-11-05      | atlas/soma/executor/pilot/liaison + 4 primitives + 2 services + 2 skills; logs in `logs/rbnx.log`              |
| `rbnx chat` tool calls                    | Verified     | 2026-11-05      | `get_state` / `snapshot` / `detect_object` / `pick` work on the real robot                                     |
| Real-robot grasping (`qmzs_grasp` pick)   | Verified     | 2026-11-05      | Green block grasped successfully with the fixed camera and desktop calibration plane (23 s recording retained) |
| `home` reset                              | Verified     | 2026-11-05      | When `home_joints` is not configured, Robonix automatically resolves it to the zero pose (initial state)       |
| place / release                           | Not verified | -               | The O6 hand is open-loop; run it on site at low speed                                                          |

See [`docs/validation.md`](docs/validation.md) for detailed evidence. These are the original deployment's records; they are retained as history and were not rerun as part of the monorepo migration.

## Repository layout

```
robonix_manifest.yaml   # full-robot manifest: catalog metadata / system / primitive / service / skill
soma.yaml               # robot description: the arm + hand + camera components and their external capabilities
urdf/                   # the lightweight combined URDF (meshes fetched from Hub when needed)
config/                 # robot-specific configuration (currently only the hand-eye calibration output directory, generated at runtime and not committed)
services/               # two MCP services: arm7aix_control / linker_hand_control (released with this repository)
assets/                 # catalog page preview image (optional; assets/robot.jpg, 1600x1000)
docs/                   # calibration instructions, validation records
build.sh start.sh setup.sh ros2_env.sh   # convenience entry points
scripts/fetch_assets.sh # optional cached download of the URDF mesh set from Robonix Hub
.env.example            # VLM credential template (.env is not committed)
LICENSE                 # MulanPSL-2.0
```

## Packages and dependencies

| Component             | Source                                                            | Role                                                                                                    |
| --------------------- | ----------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------- |
| `robot_description`   | `${ROBONIX_SOURCE_PATH}/primitives/description/robot_description` | Shared robot description primitive                                                                      |
| `arm7aix_controller`  | `${ROBONIX_SOURCE_PATH}/primitives/arm/qmzs_arm7aix`              | Seven-axis arm primitive (ROS 2 topics: joint_states/end_pose/joint_command/pos_command/enable/disable) |
| `o6_hand`             | `${ROBONIX_SOURCE_PATH}/primitives/hand/linker_o6`                | O6 dexterous hand primitive (direct CAN connection, hand/\* gRPC contract)                              |
| `orbbec_camera`       | `${ROBONIX_SOURCE_PATH}/primitives/camera/orbbec`                 | Gemini 336L RGB-D primitive (camera/\*)                                                                 |
| `arm7aix_control`     | `services/arm7aix_control` in this repository                     | MCP service: move_joint / move_pose / enable_joints / disable_joints / get_state                        |
| `linker_hand_control` | `services/linker_hand_control` in this repository                 | MCP service: hand fist / open presets                                                                   |
| `hand_gesture`        | https://github.com/syswonder/skill-hand-gesture-rbnx              | Skill: gesture animation                                                                                |
| `qmzs_grasp`          | https://github.com/syswonder/skill-qmzs-grasp-rbnx (`v0.1.3`)     | Skill: grasp/place/reset, pixel -> base localization, VLM object detection                              |

Both MCP services ship in this directory (referenced by `path:` in the manifest). Shared primitives are read from the Robonix source tree; the arm driver is migrated by this change, while the O6 hand and Orbbec camera dependencies remain separate migration PRs and must be present in the source tree before boot. The two skills are pinned to external repository URLs and versions in the manifest.

## Environment requirements

- Ubuntu 22.04 / aarch64 (x86 also works; you must provide your own CAN and serial adapters)
- ROS 2 Humble (including `rmw_zenoh_cpp`)
- Robonix CLI: complete `rbnx setup /path/to/robonix` and put `rbnx` on PATH
- Python 3.10+ (create the venv with the system Python; `--system-site-packages` reuses rclpy)

## Installation

```bash
git clone https://github.com/syswonder/robonix
cd robonix/robots/qmzs-arm7aix-o6
./setup.sh                 # create .venv, install requirements, check ROS 2 and Robonix
cp .env.example .env       # fill in VLM_BASE_URL / VLM_API_KEY / VLM_MODEL (may be left empty)
sudo usermod -aG dialout "$USER"   # serial port permissions (take effect after logging in again)
```

Bring up CAN (run after every power-on; keep the interface name consistent with `can_iface` in the manifest):

```bash
sudo ip link set can2 type can bitrate 1000000
sudo ip link set can2 up
ip -details link show can2
```

## Build

```bash
./build.sh
```

The first run clones the primitives/skills into `rbnx-boot/cache/` and compiles the vendored OrbbecSDK_ROS2 with colcon, which takes a while (only needed once). Common causes of build failure: `rbnx` is not on PATH, ROS 2 is not sourced, or the network cannot reach GitHub.

## Mesh assets

The large STL meshes referenced by `urdf/arm7aix.urdf` live in the Robonix Hub asset **`qmzs-arm7aix-meshes` v1**, shared with the `qmzs_arm7aix` arm primitive. The archive is 3.21 MiB and has SHA-256 `eb28533c5602d05c26327fe4f58f43026770ee3877751bab828eb504cdc05c2f`. They are not needed for URDF parsing, TF publication, reading joint state or sending joint commands, so `./build.sh` and normal startup do not download them.

To view or render the mesh-complete model on a development host:

```bash
bash scripts/fetch_assets.sh
# Open rbnx-boot/assets/urdf/arm7aix.urdf in the mesh consumer.
```

The script uses a fixed Hub URL, pins the SHA-256 and caches the verified zip in `${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}`. It assembles `rbnx-boot/assets/urdf/meshes/` plus a copy of the checked-in URDF without writing binaries into the tracked `urdf/` directory.

## Hand-eye calibration (required; outputs are not committed)

The grasping skill requires `config/handeye/calibration.json` (desktop homography: undistorted pixels -> base_link XY) and `config/handeye/grasp_orientation.json` (target flange Z + quaternion). These two files are **generated on site for each machine** and are not released with the repository (`config/handeye/*.json` and `*.npy` are ignored by `.gitignore`).

1. Use handeye-calibration to calibrate the camera intrinsics and the desktop plane. **The resolution must be 640x480@15 MJPG** (consistent with the camera configuration in the manifest);
2. Export `calibration.json`, `image_to_robot_xy.npy`, and `grasp_orientation.json`, and copy them into `config/handeye/`;
3. Before calibration: `detect_object` / `snapshot` / `calibration_status` work, while `pixel_to_pose` and `pick` report errors.

See [`docs/calibration.md`](docs/calibration.md) for details.

## Startup

```bash
./start.sh
```

The script loads `.env`, sources ROS 2, pre-checks the serial port and CAN, starts `rmw_zenohd` if needed, and then runs `rbnx boot`. Each of the three devices can be held by only one process (the U2CAN serial port, the CAN interface, and the Orbbec camera): stop the hand-eye calibration web page, any vendor GUI, and other camera drivers before booting. Once you have confirmed it is safe, you can run `SKIP_DEVICE_PREFLIGHT=1 ./start.sh` to skip the occupancy check.

## Acceptance

```bash
rbnx chat            # open another terminal (same environment as boot)
```

Recommended order:

1. `get_state` reads the joint state (confirm that all seven axes report feedback, without moving);
2. `snapshot` + `detect_object` confirm the camera image and detection boxes (`qmzs_grasp` defaults to `dry_run: true`, so it only computes and does not send commands);
3. Check the XY from `pixel_to_pose` against the annotated image, then set `qmzs_grasp.config.dry_run` in the manifest to `false` and boot again;
4. Real-robot pick and place: `pick` / `place` / `release` / `home`, starting unloaded and at low speed.

Record acceptance evidence (logs, screenshots, commit IDs) in [`docs/validation.md`](docs/validation.md).

## Known limitations

- Fixed base, no mobile chassis; grasp Z depends on the calibrated height and is only valid near the calibration plane.
- The dexterous hand has a six-axis structure; Soma does not provide an aggregated open/close snapshot (read `hand/get_state`).
- MIT torque mode is not exposed through Robonix.
- `qmzs_grasp`'s `grab` requires `grasp_pose` (empty by default; fill it in on site); `home` needs no configuration: when `home_joints` is not filled in, Robonix automatically resolves it to the zero pose (initial state).

## License and maintenance

- License: MulanPSL-2.0 (see `LICENSE`).
- Maintainer: `Joker.Yun <2353493891@qq.com>`.
- For code issues in primitives/skills, please file them in the respective repositories; for issues with this machine's robot parameters, manifest, and startup scripts, file them in this repository.

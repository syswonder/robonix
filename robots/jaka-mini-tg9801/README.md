# JAKA Mini + TG-9801 — Robonix deployment

This deployment lives in the Robonix main repository at `robots/jaka-mini-tg9801`. `build.sh` and `start.sh` locate the main-repo root from their own path, `cd` there, and export `ROBONIX_SOURCE_PATH` (defaulting to that root); other commands below are relative to this directory unless noted.

Robonix deployment for the fixed-base **JAKA Mini** 6-DOF arm with a **TG-9801** adaptive gripper (end RS485), an overhead **Orbbec Gemini 336L** RGBD camera, and a USB audio path. The arm and gripper are two primitives over TCP to the same JAKA controller (jkrc SDK): the main-repo `primitives/arm/jaka_mini` package serves `robonix/primitive/arm/*` and the pick-stack arm MCP contracts, while `primitives/gripper/tg9801` serves the standard `robonix/primitive/gripper/*` contracts.

The JAKA controller permits only one active jkrc session, and its RS485 signal table is global. `jaka_arm` owns that session and exposes an internal `robonix/primitive/jaka/rs485` transport; `jaka_gripper` is a client of that transport and never logs in itself. In the manifest `jaka_arm` is listed before `jaka_gripper`: Soma activates primitives in manifest order (the arm powers on the controller first) and stops them in reverse order (the gripper opens a held object before the arm homes and powers off).

Picking is handled by the vendor-neutral **pick stack** — detection → grasp planning → arm manipulation, orchestrated by the `pick` skill. The skill reaches the arm, gripper and camera only through standard Atlas contracts, so it contains no JAKA code.

![JAKA Mini 6-DOF arm with the TG-9801 gripper](assets/robot.jpg)

## Hardware & platform

| item     | value                                                                                               |
| -------- | --------------------------------------------------------------------------------------------------- |
| arm      | JAKA Mini, controller at `10.5.5.100` (config `jaka_arm.ip`)                                        |
| gripper  | TG-9801, RS485 via controller end channel (config `jaka_gripper.*`)                                 |
| camera   | Orbbec Gemini 336L (USB `2bc5:0807`), overhead/fixed — 1280×720 MJPG, depth disabled in this deploy |
| audio    | USB UGREEN CM564 (ALSA card 0), 16 kHz over `plughw` in both directions                             |
| platform | Jetson Orin, JetPack 6 (aarch64), ROS 2 Humble + `rmw_zenoh_cpp`, docker-free                       |
| base     | fixed (no mobile base, no navigation)                                                               |

## Packages

`jaka_arm`, `jaka_gripper`, `orbbec_camera`, `grasp_planning`, `arm_manipulation`, and `pick` resolve from the main-repo source tree via `path: ${ROBONIX_SOURCE_PATH}/...`; `object_detect_for_arm` is the only package still fetched via `url:` + `branch:` into `rbnx-boot/cache/` at boot. The `audio_driver`, `audio_client_bridge`, `client_gateway`, and `speech` packages also come from the source tree via `path:`.

| component               | package                                                                                                         | role                                                                                                                                                                    |
| ----------------------- | --------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `jaka_arm`              | `primitives/arm/jaka_mini` (main repo)                                                                          | Arm primitive and the single jkrc session owner: `robonix/primitive/arm/*`, the pick-stack arm MCP contracts, and the internal `robonix/primitive/jaka/rs485` transport |
| `jaka_gripper`          | `primitives/gripper/tg9801` (main repo)                                                                         | TG-9801 gripper primitive: standard `robonix/primitive/gripper/*` (`state`, `state_snapshot`, `get_state`, `info`, `grip`, `open`), using the arm's RS485 transport     |
| `orbbec_camera`         | `primitives/camera/orbbec` (main repo)                                                                          | Camera primitive: `camera/{rgb,depth,camera_info}`, preview `snapshot`/`depth_snapshot`, and full-resolution `calibrated_snapshot`                                      |
| `object_detect_for_arm` | [syswonder/service-object-detect-for-arm-rbnx](https://github.com/syswonder/service-object-detect-for-arm-rbnx) | Detection service (`main`, fetched via `url:`): calibrated frame → open-vocabulary bbox                                                                                 |
| `grasp_planning`        | `services/grasp_planning` (main repo)                                                                           | Grasp/place planning from observation, detection, calibration and profile                                                                                               |
| `arm_manipulation`      | `services/arm_manipulation` (main repo)                                                                         | Arm motion service over the standard arm contracts                                                                                                                      |
| `pick`                  | `skills/pick` (main repo)                                                                                       | Skill: `robonix/skill/pick/{pick,place,home,status,cancel,destinations}`                                                                                                |

> **Primitive dependencies.** The pick-stack arm contracts (`arm/state_snapshot`, `native_move_*`) and the calibrated-camera interface (`calibrated_snapshot`, K/D fingerprint) were added by the migrated main-repo primitives (`primitives/arm/jaka_mini`, and the camera primitive). Ensure the main-repo checkout (and `rbnx-boot/cache/` for the cached external package) is refreshed past those merge commits before booting or relying on `detect` / `pick`.
>
> **Gripper split.** `jaka_gripper` is its own primitive package (`primitives/gripper/tg9801`); `jaka_arm` (`primitives/arm/jaka_mini`) owns the single jkrc session and exposes the RS485 transport. Both resolve from `${ROBONIX_SOURCE_PATH}`, which `build.sh` / `start.sh` export by default.
>
> **Pick-stack resolution.** `orbbec_camera`, `grasp_planning`, `arm_manipulation`, and `pick` resolve from the main-repo source tree via `${ROBONIX_SOURCE_PATH}/...`; `object_detect_for_arm` remains pinned to its `main` branch through `url:`. `start.sh` uses `--no-update-check` and the pre-boot freshness check only reports. Run `rbnx update` (needs network) to refresh the cached external package after upstream changes.

## Pick stack

The `pick` skill orchestrates one asynchronous operation through these contracts:

1. **detect** — `object_detect_for_arm` resolves the camera provider and captures a full-resolution calibrated frame through `robonix/primitive/camera/capture` (`camera_protocol: standard`), then runs the configured backend (`vlm`: open vocabulary, image sent to `DETECT_VLM_BASE_URL`). This deploy disables depth and uses the planar 2D path, so detection needs no `rgbd` calibration.
2. **plan** — `grasp_planning` combines the observation, detection, `config/grasp/calibration.json` and the `tabletop` profile into TCP grasp candidates (approach / grasp / retreat).
3. **move** — `arm_manipulation` (`move_to_pose` / `move_to_joints` / `move_to_named`) drives `jaka_arm`'s `native_move_*` contracts and verifies arrival from measured `state_snapshot`.
4. **grip** — the skill calls `jaka_gripper`'s `robonix/primitive/gripper/grip` / `open` and reads `robonix/primitive/gripper/get_state` over gRPC (`gripper_feedback_transport: grpc`) for the grasp verdict, avoiding a ROS message dependency in the skill process.

Execution policy lives under `profiles.<id>.execution` in `config/manipulation/grasp_profiles.yaml`: `auto_place: false`, `auto_enable_arm: false`, `arm_enable_timeout_s: 10.0` and `default_place_destination: box` (inactive while `auto_place` is false). `end_effector_provider_id: jaka_gripper` in `skill: name: pick` points the skill's gripper calls at the new primitive; arm motion still goes through `arm_manipulation` (`arm_provider_id: jaka_arm`). Calling `home` while holding an object is rejected; place the object first.

Invoke through Pilot, which plans the skill call:

```bash
rbnx ask 'pick up the tomato'
```

or call `robonix/skill/pick/pick` directly from any MCP client with `{"object_description": "...", "request_id": "<new UUID>"}`. Use `robonix/skill/pick/destinations` to list configured place locations and aliases before asking for a non-default destination.

Placement currently supports configured named destinations (`place_locations.json`, default `box`) and explicit `pose_json`. Free-text visual placement would require a `placement.release_offset_m` in the grasp profile and is not configured in this deployment.

### Deployment configuration

| file                                      | contents                                                                                                                                                                                                               |
| ----------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `config/manipulation/workcell.yaml`       | `frame_id: base`, calibration / ready-pose / place-location paths, named poses, workspace bounds, `maximum_speed_scale: 0.8`, `motion_timeout_s: 120`, tolerances                                                      |
| `config/manipulation/grasp_profiles.yaml` | `tabletop` profile: `strategy: planar_top`, vertical approach, `approach_height_m: 0.06`, `retreat_distance_m: 0.11`, speed scale 0.8, `jaw_axis_offset_deg: -90`, gripper tolerance 5 mm, max calibration error 10 mm |
| `config/grasp/calibration.json`           | `jaka-planar-handeye-v1`: `pixel_to_xy` (3×3, **mm**), `camera_key`, `z_mm`, orientation, valid pixel polygon, `max_error_mm`                                                                                          |
| `config/grasp/ready_pose.json`            | `home`/`observe` pose: all-zero joints, TCP `[0, -6, 767.5] mm`                                                                                                                                                        |
| `config/grasp/place_locations.json`       | Named release locations (`box`: `[-150, 180] mm`, 60 mm release height)                                                                                                                                                |

The workcell `workspace_m` gates all motion and its y-min is `-0.05` m so the home/observe TCP at y = `-0.006` m stays inside it. The calibrated pick area is narrower — x[-0.20, 0.20], y ≈ 0.12–0.40 m at z = 125 mm — and is gated by `valid_pixel_polygon` in `calibration.json` (a conservative approximation of the inverse-homography image of that rectangle, slightly inset at two corners).

The camera primitive derives its `camera_key` from the actual device (serial, intrinsics, resolution, format, processing) at activation and compares it with the manifest's `expected_camera_key`; a mismatch fails activation. That value must equal `camera_key` in `calibration.json`, and the frame carries the actual K/D/metadata back to consumers. The pick stack *rejects* a calibration image mode it cannot reproduce rather than silently using different pixels.

## Calibration

`config/grasp/calibration.json` is measured on site with the in-tree bench under `tools/calibration/` — a cv2-GUI tool (served as a browser page on headless machines) for this JAKA Mini + Gemini 336L pair. The arm side reuses the arm primitive's `JakaDriver` + `Rs485Transport` and the gripper primitive's `Tg9801Gripper` (probed from `${ROBONIX_SOURCE_PATH}/primitives/arm/jaka_mini` and `${ROBONIX_SOURCE_PATH}/primitives/gripper/tg9801`, else `rbnx-boot/cache/`), sharing one jkrc session, so the tool ships no jkrc/gripper code and no SDK binaries; the intrinsics (`camera_matrix` / `dist_coeffs`) are supplied by the operator as `tools/calibration/intrinsics-data/*.npy` (gitignored), rebuilt from `calibration.json`'s `camera.K/D` after a camera change. `dist_coeffs.npy` may hold 5 or 8 coefficients; the deployment JSON keeps 8 (`k1, k2, p1, p2, k3, 0, 0, 0`).

Run it with robonix **stopped** (the camera and the controller are single-owner), workspace clear, estop at hand:

```bash
bash tools/calibration/setup_venv.sh
cd tools/calibration && .venv/bin/python calibrate_handeye_2d.py            # default: calibrate
cd tools/calibration && .venv/bin/python calibrate_handeye_2d.py --mode test
```

Then convert the `.npy` artifacts into the deployment JSON:

```bash
cd tools/calibration && .venv/bin/python export_calibration.py
```

The converter reads `artifacts/2d_homography.npy` (metres), writes `pixel_to_xy` in **millimetres** (`diag(1000,1000,1) @ H`), copies K/D from `intrinsics-data/` (normalizing D to 8 coefficients), reads `z_mm` from `tools/calibration/config.yaml`'s `default_desktop_height`, and recomputes `max_error_mm` from the matching image/robot point artifacts (inlier RANSAC error, same as the calibration tool). `accepted` is set from that error against `--max-error-mm` (default 10 mm, matching the tabletop profile), and is cleared when the error cannot be recomputed. Orientation metadata is preserved; `valid_pixel_polygon` is remapped through the old/new homographies when the matrix changes. `camera_key` is only preserved while K/D are unchanged: after a camera or intrinsics change pass `--camera-key <sha256>` (the actual fingerprint printed by the camera activation error) and update `expected_camera_key` in the manifest (the converter warns if they differ); `--image-size WIDTH HEIGHT` updates the resolution metadata. The matrix is only valid at 1280×720 on undistorted frames — the tool pins the stream and warns loudly on any fallback; the camera primitive in `robonix_manifest.yaml` pins the same image mode through `expected_camera_key` (which must equal this file's `camera_key`). Full flow and gotchas: `tools/calibration/README.md`.

## Voice

The voice loop is `mic → asr_stream → voiceprint (absent → degraded) → pilot → tts`, driven by Liaison (`system.liaison`):

- `audio_driver` binds the robot's USB codec at 16 kHz (`plughw:CARD=Audio,DEV=0`) for both capture and playback; `speaker_sample_rate` is pinned to 16 kHz so TTS is not played 1.5× fast.
- `audio_client_bridge` optionally exposes the operator PC's mic/speaker through the same contracts. It uses `transport: reverse` (robot listens on `0.0.0.0:60002`, the client dials out) and has **no TLS/auth** — keep it on a trusted LAN or Tailscale.
- `speech` provides ASR/TTS. Credentials live only in the environment (`TENCENTCLOUD_SECRET_ID` / `TENCENTCLOUD_SECRET_KEY`, `TENCENT_ASR_APPID`), sourced from `.vlmkey` by `start.sh`; the manifest forwards `TENCENT_ASR_APPID` and pins the region/voice. Both `env.SPEECH_BACKEND` and the service's `speech_backend` are `tencent`; missing credentials leave ASR/TTS unavailable (the speech log names the missing variable).

## Estop recovery

After the emergency stop is released (pendant knob pulled up; the controller is usually powered off), `tools/jaka_estop_recover.py` resets it over raw jkrc: clear error → power on → enable → confirmation → slow move to Home (all-zeros) → disable and power off. It reuses the calibration bench's plumbing (arm package probe, `arm_port` from `tools/calibration/config.yaml`, the Python 3.10 venv) and bypasses the runtime's `motion_enabled` gate — run it with robonix **stopped**:

```bash
tools/calibration/.venv/bin/python tools/jaka_estop_recover.py
```

## URDF

`urdf/robot.urdf` is the JAKA app export of the real JAKA Mini (the STL meshes are hosted on Robonix Hub, see below). It is consumed by Soma (`urdf.path` in `soma.yaml`), which serves the raw XML to `robot_description` via `get_urdf`.

The export was post-processed for this deployment: the 6 arm joints were renamed `link_002_joint..link_007_joint` → `joint_1..joint_6` so `robot_state_publisher` matches the `joint_states` names published by the `jaka_arm` provider. The bare two-finger model was replaced on 2026-11-03 by the flange + drive disc + connecting rods + jaws chain (`gripper_flange` … `gripper_finger_r`): `gripper_joint` is a real URDF joint and the second jaw follows it through `<mimic>`. After the gripper split, `/jaka/joint_states` carries only the six arm joints; gripper status is published through the standard `robonix/primitive/gripper/state` contract by `jaka_gripper` and is not injected back into the arm joint stream. Re-apply the joint renames if the URDF is re-exported from the JAKA app (see the note in `soma.yaml`).

## URDF meshes (Robonix Hub)

The STL meshes are not committed to the main repository. `urdf/robot.urdf` is the lightweight text kept in-tree; its `<mesh filename="meshes/...">` paths resolve to `urdf/meshes/` once the meshes are fetched.

The meshes are published as the Robonix Hub asset `jaka-mini-tg9801-meshes` (kind `robot_mesh`, version `v1`, robot `jaka-mini-tg9801`, license `Apache-2.0`). The upload archive is `jaka-mini-tg9801-meshes-v1.zip`: its root holds `asset_manifest.yaml` and the mesh files live under `urdf/meshes/*.stl`, so unpacking it into this package directory produces `urdf/meshes/` and the URDF's relative `meshes/...` filenames match.

`config/assets.yaml` holds the public Hub download `url` and `sha256` (empty until the asset is uploaded and approved). Until both are filled in, `scripts/fetch_meshes.sh` prints the upload instructions and exits non-zero without touching the tree:

```bash
bash scripts/fetch_meshes.sh
```

To publish or update the asset:

1. Package the meshes with `asset_manifest.yaml` at the zip root (`kind: robot_mesh`, `asset_id: jaka-mini-tg9801-meshes`, `robot: jaka-mini-tg9801`, `version: v1`, `license: Apache-2.0`, `description: "JAKA Mini + TG-9801 URDF STL meshes"`) and `urdf/meshes/*.stl` under it.
2. Sign in at https://hub.robonix.cn (GitHub login, or generate a personal API Key for the curl upload), open "Upload asset", and fill: asset type `robot_mesh` (robot mesh), asset ID `jaka-mini-tg9801-meshes`, version `v1`, robot `jaka-mini-tg9801`, license `Apache-2.0`, file `jaka-mini-tg9801-meshes-v1.zip`. Approved versions are immutable: bump the version (e.g. `v2`) for updates.
3. After approval, copy the public download link and SHA-256 into `config/assets.yaml`. The public URL rule is `https://hub.robonix.cn/download/robot-assets/<kind>/<asset_id>/<version>/<filename>`, e.g. `https://hub.robonix.cn/download/robot-assets/robot_mesh/jaka-mini-tg9801-meshes/v1/jaka-mini-tg9801-meshes-v1.zip`.
4. Run `bash scripts/fetch_meshes.sh`: it downloads to `${ROBONIX_ASSETS_CACHE:-~/.cache/robonix/assets}/<sha256>.zip`, verifies the archive with `sha256sum -c`, then cleans and unpacks it into `urdf/meshes/` (idempotent).

`urdf/meshes/` is gitignored.

## Prerequisites

- Robonix tooling: `make install` from this main-repo checkout, then `rbnx setup <main repo dir>`; `build.sh` / `start.sh` default `ROBONIX_SOURCE_PATH` to the repo root for the in-tree `speech` service.

- One-time host setup (installs `robot_state_publisher` + nav/sensor msgs and the systemd-owned Zenoh router):

  ```bash
  sudo bash setup-native-boot.sh
  ```

  The ROS 2 runtime also needs `ros-humble-rclpy` and `ros-humble-rmw-zenoh-cpp`; install them if missing:

  ```bash
  sudo apt install ros-humble-rclpy ros-humble-rmw-zenoh-cpp
  ```

- Camera C++ build deps (native Orbbec driver) — once per machine, needs sudo: run the Orbbec camera primitive's `scripts/install_deps.sh` (see that package's README).

- Secrets in `.vlmkey` (copy `.vlmkey.example`): `VLM_BASE_URL` / `VLM_API_KEY` / `VLM_MODEL` for Pilot; `DETECT_VLM_BASE_URL` / `DETECT_VLM_API_KEY` / `DETECT_VLM_MODEL` for object detection; optional Tencent speech keys.

- First-time build: `bash robots/jaka-mini-tg9801/build.sh` (the boot-time inline-build fallback does not prepare the codegen interpreter).

## Build

```bash
bash robots/jaka-mini-tg9801/build.sh
```

Run it from the main repo root (or from this directory; the script locates the root from its own path). It exports `ROBONIX_SOURCE_PATH` (default: repo root) and `RBNX_CODEGEN_PYTHON`, prepares the deployment venv at `robots/jaka-mini-tg9801/.venv` (grpcio 1.80.0 / protobuf 6.33.6 / grpcio-tools 1.76.0, `--system-site-packages` so system `rclpy` is visible), then runs `rbnx build --no-update-check -f robots/jaka-mini-tg9801/robonix_manifest.yaml` from the repo root, so builds stay offline. `jaka_arm` / `jaka_gripper` build directly from `primitives/arm/jaka_mini` / `primitives/gripper/tg9801`, the other main-repo packages build from their `${ROBONIX_SOURCE_PATH}/...` paths, and the url-based `object_detect_for_arm` package is fetched into `robots/jaka-mini-tg9801/rbnx-boot/cache/`.

> **Camera build note (native):** the Orbbec driver colcon-builds the vendored `OrbbecSDK_ROS2`, which needs ROS 2 C++ deps (`rclcpp`, `image_transport`, `cv_bridge`, `camera_info_manager`, `tf2_ros`, …) absent from this Jetson's minimal `/opt/ros/humble`. Install them once with the `install_deps.sh` command above; the camera build fails fast with that pointer. The arm-only stack builds without them.

## Boot

```bash
# standard entry — sources .vlmkey, owns the Zenoh router, boots
# robots/jaka-mini-tg9801/robonix_manifest.yaml
bash robots/jaka-mini-tg9801/start.sh

# bare boot (requires .vlmkey vars in the shell and a running Zenoh router)
export ROBONIX_SOURCE_PATH="$(pwd)"
rbnx boot -f robots/jaka-mini-tg9801/robonix_manifest.yaml

# offline / pinned cache: skip the pre-boot per-package `git fetch`
rbnx boot --no-update-check -f robots/jaka-mini-tg9801/robonix_manifest.yaml
```

The manifest's `env:` block sets `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION: rmw_zenoh_cpp`, and puts `robots/jaka-mini-tg9801/.venv/bin` on `PATH` (expanded from `${ROBONIX_SOURCE_PATH}`). Invoke from the repo root with the manifest path relative to it: rbnx resolves `rbnx-boot/`, `logs/`, the manifest's `soma.yaml` and package paths from the manifest's own directory (`robots/jaka-mini-tg9801/`). The Zenoh router PID and log stay under `robots/jaka-mini-tg9801/rbnx-boot/`.

**Safety gate.** The committed manifest has `jaka_arm.config.motion_enabled: true` and `jaka_gripper.config.motion_enabled: true`, enabled 2026-12-17 for live pick after confirming the cell was clear and the arm stationary. Each gate only controls its own primitive: while false, arm motion commands or gripper `grip`/`open` are rejected respectively; feedback and metadata stay available. Keep both gates aligned: the gripper releases on shutdown only while `jaka_gripper.motion_enabled` is true, while `jaka_arm` still homes under its own gate. For read-only bring-up or after moving the cell, set both to `false`, boot to verify feedback and estop, then re-enable (see each primitive's `config.spec`). `move_timeout_s: 70` keeps moves under the arm service's 75 s client timeout; `shutdown_home_joints` parks the arm on teardown, after `jaka_gripper` has opened the jaws (reverse manifest stop order).

The pre-boot freshness check only *reports*; it never pulls. When it marks a package behind, run `rbnx update` (needs network) before booting.

## Acceptance record

| stage         | command                                                                                                                                                                                                                   | expected                                                                                                                      |
| ------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------- |
| static        | `bash robots/jaka-mini-tg9801/build.sh`                                                                                                                                                                                   | all packages built; codegen uses the deploy venv interpreter                                                                  |
| unit          | `cd primitives/arm/jaka_mini && .venv/bin/python -m unittest jaka_arm.tests.test_driver jaka_arm.tests.test_rs485` and `cd primitives/gripper/tg9801 && .venv/bin/python -m unittest discover -s jaka_gripper/tests -t .` | all tests pass                                                                                                                |
| read-only arm | `jaka_arm.config.motion_enabled: false`, `bash robots/jaka-mini-tg9801/start.sh`                                                                                                                                          | `joint_states` (six arm joints)/`end_pose` stream; no `gripper_joint` in the arm stream                                       |
| single joint  | `motion_enabled: true`, publish a small delta on `/jaka/joint_command`                                                                                                                                                    | joints follow, limits hold, estop works                                                                                       |
| gripper       | `ros2 service call /jaka/gripper/info gripper/srv/GetGripperInfo` on provider `jaka_gripper`; `grip` + `open`; MCP `gripper/state_snapshot`                                                                               | info reports 0-0.098 m, no effort; grip/open dispatch; state topic and `get_state` show holding/not-holding (~0.3 Hz refresh) |
| camera        | `bash robots/jaka-mini-tg9801/start.sh`, `rbnx caps -v`                                                                                                                                                                   | `orbbec_camera` ACTIVE; `camera/rgb` 1280×720; `calibrated_snapshot` returns full-resolution JPEG + `camera_key`              |
| detection     | `robonix/service/perception/object_detect_for_arm/detect` with a VLM description                                                                                                                                          | bbox in the calibrated image, fresh frame                                                                                     |
| pick (dry)    | `motion_enabled: false`, ask Pilot to pick a visible object                                                                                                                                                               | detect + plan resolve; motion refuses with the `motion_enabled` hint                                                          |
| pick (live)   | `motion_enabled: true`, calibrated                                                                                                                                                                                        | arm descends on the detected object, closes, lifts; `gripper/state_snapshot` reports holding                                  |
| voice         | `bash robots/jaka-mini-tg9801/start.sh`, talk to Liaison (`rbnx chat`)                                                                                                                                                    | ASR → Pilot → TTS round trip; voiceprint absent degrades cleanly                                                              |
| shutdown      | Ctrl-C                                                                                                                                                                                                                    | `jaka_gripper` opens first, then arm returns to `shutdown_home_joints` (all-zeros), motion stops, arm powered off, logs clean |

Fill in the robot revision, Robonix commit (`git -C <robonix> rev-parse HEAD`) and measured gripper open reading here after acceptance.

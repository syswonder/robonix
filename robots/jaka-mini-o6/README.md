# JAKA Mini + LinkerHand O6 — Robonix deployment

This deployment lives in the Robonix main repository at `robots/jaka-mini-o6`. `build.sh` and `start.sh` locate the main-repo root from their own path, `cd` there, and export `ROBONIX_SOURCE_PATH` (defaulting to that root); other commands below are relative to this directory unless noted.

Robonix deployment for the fixed-base **JAKA Mini** 6-DOF arm with a **LinkerHand O6** six-axis dexterous hand, an overhead **Orbbec Gemini 336L** RGBD camera, and a USB audio path. The arm and hand are two primitives from the main repo: `primitives/arm/jaka_mini` serves `robonix/primitive/arm/*` and owns the single jkrc session + internal `robonix/primitive/jaka/rs485` transport, while `primitives/hand/linker_o6` serves `robonix/primitive/hand/*` and consumes that transport over the controller's end RS485L channel.

The JAKA controller permits only one active jkrc session, and its RS485 signal table is global. `jaka_arm` owns that session; `o6_hand` is a client of the arm's RS485 transport and never logs in itself. In the manifest `jaka_arm` is listed before `o6_hand`: Soma activates primitives in manifest order (the arm powers on the controller first) and stops them in reverse order (the hand opens/releases a held object before the arm homes and powers off).

The TG-9801 gripper variant of this deployment lives at `robots/jaka-mini-tg9801`.

![JAKA Mini arm with the LinkerHand O6 hand](assets/robot.jpg)

## Hardware & platform

| item         | value                                                                                                                           |
| ------------ | ------------------------------------------------------------------------------------------------------------------------------- |
| arm          | JAKA Mini, controller at `10.5.5.100` (config `jaka_arm.ip`)                                                                    |
| end effector | LinkerHand O6 six-axis dexterous hand, RS485 Modbus RTU via the controller end channel (slave `0x27` right; config `o6_hand.*`) |
| camera       | Orbbec Gemini 336L (USB `2bc5:0807`), overhead/fixed — RGBD, 1280×720                                                           |
| audio        | USB UGREEN CM564 (ALSA card `Audio`), 16 kHz over `plughw` in both directions                                                   |
| platform     | Jetson Orin, JetPack 6 (aarch64), ROS 2 Humble + `rmw_zenoh_cpp`, docker-free                                                   |
| base         | fixed (no mobile base, no navigation)                                                                                           |

## Packages

`jaka_arm`, `o6_hand`, `robot_description`, `orbbec_camera`, `audio_driver`, `audio_client_bridge`, and `speech` resolve from the main-repo source tree via `path: ${ROBONIX_SOURCE_PATH}/...`; the `jaka` skill is the only package fetched via `url:` + `branch:` into `rbnx-boot/cache/` at boot.

| component             | package                                                                                | role                                                                                                                                                                                              |
| --------------------- | -------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `jaka_arm`            | `primitives/arm/jaka_mini` (main repo)                                                 | Arm primitive and the single jkrc session owner: `robonix/primitive/arm/*` plus the internal `robonix/primitive/jaka/rs485` transport                                                             |
| `o6_hand`             | `primitives/hand/linker_o6` (main repo)                                                | LinkerHand O6 hand primitive: `hand/{info,move_joint,set_joint_speed_limits,set_joint_torque_limits,get_state,state_joint}`, using the arm's RS485 transport by default (`transport: jaka_rs485`) |
| `robot_description`   | `primitives/description/robot_description` (main repo, `package_manifest.native.yaml`) | Native `robot_state_publisher`; whole-body URDF from Soma                                                                                                                                         |
| `orbbec_camera`       | `primitives/camera/orbbec` (main repo)                                                 | Camera primitive: `camera/{rgb,depth,camera_info}` (Gemini 336L via `gemini_330_series.launch.py`)                                                                                                |
| `audio_driver`        | `primitives/audio/alsa` (main repo)                                                    | Robot-side USB sound card — mic and headphone jack, 16 kHz both ways                                                                                                                              |
| `audio_client_bridge` | `primitives/audio/client_bridge` (main repo)                                           | Operator PC mic/speaker over `ws://<robot>:60002` (`transport: reverse`); the current TTS sink                                                                                                    |
| `speech`              | `services/speech` (main repo)                                                          | ASR + TTS + wake word, `speech_backend: tencent`, `default_speaker_provider_id: audio_client_bridge`                                                                                              |
| `jaka`                | [syswonder/skill-jaka-grasp-rbnx](https://github.com/syswonder/skill-jaka-grasp-rbnx)  | Grab/release/home/place/pick + `jaka_fixed_grasp`; unchanged by the hand swap                                                                                                                     |

> **Hand link.** `o6_hand` defaults to `transport: jaka_rs485` (controller end RS485L, `rs485_chn: 1`, `baudrate: 115200`), riding `jaka_arm`'s session. A direct USB-RS485/CH340 alternative (`transport: rs485`, `modbus_port: /dev/serial/by-id/usb-1a86_USB_Serial-if00-port0`) is documented in `docs/hand-usb-migration-zh.md` and commented in the manifest; it needs the `ch341` kernel module (`tools/ch340-driver/`) and the udev rule from `setup-native-boot.sh`.

## Hand interface

`o6_hand` serves the global hand contracts:

| capability                     | transport | what                                                       |
| ------------------------------ | --------- | ---------------------------------------------------------- |
| `hand/info`                    | gRPC      | six control axes with finger/type/description              |
| `hand/move_joint`              | gRPC      | position by axis name, normalized `[0,1]` (1 = flexed)     |
| `hand/set_joint_speed_limits`  | gRPC      | per-axis speed ceilings                                    |
| `hand/set_joint_torque_limits` | gRPC      | per-axis torque ceilings                                   |
| `hand/get_state`               | gRPC      | fresh measured round: positions, moving, faults, timestamp |
| `hand/state_joint`             | ROS 2     | `/hand/state_joint`, normalized positions                  |

The six axes are `thumb_cmc_pitch`, `thumb_cmc_yaw`, `index_mcp_pitch`, `middle_mcp_pitch`, `ring_mcp_pitch`, `pinky_mcp_pitch` — the same names the URDF uses, so the hand joints match by name. The distal joints are mechanically coupled and are not separate axes. Positions are normalized (0 = extended, 1 = fully flexed; thumb opposition 0 = neutral, 1 = full); limits are 0 = minimum, 1 = maximum. On the JAKA controller link a six-axis acquisition takes ~1–2.3 s, so the state stream is slower than the arm's 50 Hz; a lost answer reads as closed, so judge a grasp after a settled reading.

## Pick skill (camera-driven grasp)

`jaka_pick` locates a named object and grasps it: resolve `camera/rgb` → grab a frame → detect → a calibrated **2D hand-eye homography** maps the bbox centre to arm `base_link` XY → grasp at `(x, y, desktop_height)` with a vertical-down orientation. It reuses the same grasp segment as `grab`.

Three `detect_scheme` modes (this deploy runs `auto`):

- **`yolo`**: in-process yolo11-obb — the fruit model (`carrot`/`potato`/`tomato`) at `YOLO_MODEL_PATH`; two-frame consistency filters flicker; Chinese phrasing maps via `yolo_class_aliases`; OBB rotation aligns gripper yaw to the object's long edge (`rz = grasp_yaw_offset_deg - yaw`).
- **`vlm`**: open-vocabulary multimodal detection (pixel bbox, no rotation → fixed `grasp_rpy`).
- **`auto`** (deploy): names the weights cover take yolo; anything else takes the VLM. A yolo miss is not retried through the VLM; unloadable weights degrade to the VLM. `deepseek-v4-flash` accepts images (~2 px error on a known 1280×720 target); `deepseek-v4-pro` rejects them — never point `vlm_model` there.

**Calibration is required and on-site.** `pick` is unavailable until you set, in `robonix_manifest.yaml`'s `skill: - name: jaka` config block:

- `homography_matrix` — 3×3 pixel→base_link, calibrated at 1280×720;
- the scheme's detector: `YOLO_MODEL_PATH` or `vlm_base_url` / `vlm_api_key` / `vlm_model` (**multimodal** endpoint);
- `desktop_height` — the table height in `base_link` (grasp z, 0.14 m here).

The skill still drives `gripper_joint`; its open/full-grasp gesture maps to the O6 open/grasp poses (`gripper_repeats: 1`, `gripper_settle_s: 1.0` — each command already writes speed → torque → angle itself).

## Calibration

`jaka_pick`'s `homography_matrix` is measured on site with the in-tree bench under `tools/calibration/` — a cv2-GUI tool (served as a browser page on headless machines) for this JAKA Mini + Gemini 336L pair. There are two entry points sharing the same artifacts:

- **Web station** (`tools/calibration/station/`, port 8080): button-driven intrinsics → hand-eye → verify pages. `from-manifest` intrinsics import, self-check page, hardware-owner lock.
- **CLI bench** (`calibrate_handeye_2d.py`, cv2 mirror on port 8079): the original keyboard flow, kept as the fallback.

The bench imports `JakaDriver` from a checkout containing `jaka_arm/driver.py` (`jaka_arm_package_path` in `tools/calibration/config.yaml`, else auto-probe of sibling checkouts / `rbnx-boot/cache/`). If that driver supports the O6 open/close gesture, set `end_effector: hand`; otherwise point `jaka_arm_package_path` at the driver/package that does.

Run either with robonix **stopped** (the camera and the controller are single-owner), workspace clear, estop at hand:

```bash
bash tools/calibration/setup_venv.sh
cd tools/calibration && .venv/bin/python station/app.py --port 8080          # web station
cd tools/calibration && .venv/bin/python calibrate_handeye_2d.py            # default: calibrate
cd tools/calibration && .venv/bin/python calibrate_handeye_2d.py --mode test
```

The tool prints the fitted matrix as ready-to-paste YAML rows; hand-copy it into `homography_matrix` in `robonix_manifest.yaml`. `desktop_height` is *not* produced by the tool; it must stay 0.14 m (and in sync with `tools/calibration/config.yaml`'s `default_desktop_height`). The matrix is only valid at 1280×720 on undistorted frames. Full flow and gotchas: `tools/calibration/README.md`.

## Estop recovery

After the emergency stop is released (pendant knob pulled up; the controller is usually powered off), `tools/jaka_estop_recover.py` resets it over raw jkrc: clear error → power on → enable → confirmation → slow move to Home (all-zeros) → disable and power off. Run it with robonix **stopped** (it opens its own jkrc session; the stack must not hold the controller):

```bash
tools/calibration/.venv/bin/python tools/jaka_estop_recover.py
```

## Voice

The voice loop is `mic → asr_stream → voiceprint (absent → degraded) → pilot → tts`, driven by Liaison (`system.liaison`):

- `audio_driver` binds the robot's USB codec at 16 kHz (`plughw:CARD=Audio,DEV=0`) for both capture and playback; `speaker_sample_rate` is pinned to 16 kHz so TTS is not played 1.5× fast.
- `audio_client_bridge` optionally exposes the operator PC's mic/speaker through the same contracts. It uses `transport: reverse` (robot listens on `0.0.0.0:60002`, the client dials out) and has **no TLS/auth** — keep it on a trusted LAN or Tailscale. It is the current TTS sink because the card's headphone jack has no speaker attached; once speakers are plugged in, point `default_speaker_provider_id` at `audio_driver`.
- `speech` provides ASR/TTS. Credentials live only in the environment (`TENCENTCLOUD_SECRET_ID` / `TENCENTCLOUD_SECRET_KEY`, `TENCENT_ASR_APPID`), sourced from `.vlmkey` by `start.sh`; the manifest forwards `TENCENT_ASR_APPID` and pins the region/voice. Both `env.SPEECH_BACKEND` and the service's `speech_backend` are `tencent`; missing credentials leave ASR/TTS unavailable.

`SPEECH_BACKEND=tencent` in `env:` keeps the build from pulling the local model stack (~1 GB Paraformer; Whisper's one-shot weights are 20 GB).

## URDF

`urdf/robot.urdf` is the JAKA app export of the real JAKA Mini with the O6 hand chain and its 45° adapter grafted on. It is consumed by Soma (`urdf.path` in `soma.yaml`), which serves the raw XML to `robot_description` via `get_urdf`.

The export was post-processed for this deployment:

- The 6 arm joints were renamed `link_002_joint..link_007_joint` → `joint_1..joint_6` so `robot_state_publisher` matches the `joint_states` names published by `jaka_arm`.
- The TG-9801 two-finger chain was replaced by the O6 hand chain (17 links, 6 actuated `revolute` joints `thumb_cmc_pitch`/`thumb_cmc_yaw`/`*_mcp_pitch`, 5 `mimic` distal joints, 5 fingertip frames; meshes under `urdf/meshes/right_hand/`). Joint names match the axis names `o6_hand` reports through `hand/info`.
- The mount is derived from the supplied JAKA Mini flange → O6 adapter STEP (not kept in this repo); its tessellated mesh is `urdf/meshes/adapter/jaka_o6_adapter.stl` and the chain is `link_007 → jaka_o6_adapter_link → hand_base_link`. The adapter is clocked so adapter +X maps to the flange hole at +33.04°; the hand is clocked 270° about its bottom (+Z) axis relative to the adapter (`adapter_to_hand` yaw `4.712389`). Re-check pick heights if the real clocking differs.
- `link_007` carries only the four JAKA wrist parts (the TG-9801 visuals were removed).

## URDF meshes (Robonix Hub)

The STL meshes are not committed to the main repository. `urdf/robot.urdf` is the lightweight text kept in-tree; its `<mesh filename="meshes/...">` paths resolve to `urdf/meshes/` once the meshes are fetched.

The meshes are published as the Robonix Hub asset `jaka-mini-o6-meshes` (kind `robot_mesh`, version `v1`, robot `jaka-mini-o6`, license `Apache-2.0`). The upload archive is `jaka-mini-o6-meshes-v1.zip`: its root holds `asset_manifest.yaml` and the mesh files live under `urdf/meshes/*.stl`, so unpacking it into this package directory produces `urdf/meshes/` and the URDF's relative `meshes/...` filenames match (including `meshes/right_hand/` and `meshes/adapter/`).

`config/assets.yaml` holds the public Hub download `url` and `sha256` (empty until the asset is uploaded and approved). Until both are filled in, `scripts/fetch_meshes.sh` prints the upload instructions and exits non-zero without touching the tree:

```bash
bash robots/jaka-mini-o6/scripts/fetch_meshes.sh
```

To publish or update the asset:

1. Package the meshes with `asset_manifest.yaml` at the zip root (`kind: robot_mesh`, `asset_id: jaka-mini-o6-meshes`, `robot: jaka-mini-o6`, `version: v1`, `license: Apache-2.0`, `description: "JAKA Mini + LinkerHand O6 URDF STL meshes"`) and `urdf/meshes/**` under it.
2. Sign in at https://hub.robonix.cn (GitHub login, or generate a personal API Key for the curl upload), open "Upload asset", and fill: asset type `robot_mesh`, asset ID `jaka-mini-o6-meshes`, version `v1`, robot `jaka-mini-o6`, license `Apache-2.0`, file `jaka-mini-o6-meshes-v1.zip`. Approved versions are immutable: bump the version (e.g. `v2`) for updates.
3. After approval, copy the public download link and SHA-256 into `config/assets.yaml`. The public URL rule is `https://hub.robonix.cn/download/robot-assets/<kind>/<asset_id>/<version>/<filename>`.
4. Run `bash robots/jaka-mini-o6/scripts/fetch_meshes.sh`: it downloads to `${ROBONIX_ASSETS_CACHE:-~/.cache/robonix/assets}/<sha256>.zip`, verifies the archive with `sha256sum -c`, then cleans and unpacks it into `urdf/meshes/` (idempotent).

`urdf/meshes/` is gitignored.

## Prerequisites

- Robonix tooling: `make install` from this main-repo checkout, then `rbnx setup <main repo dir>`; `build.sh` / `start.sh` default `ROBONIX_SOURCE_PATH` to the repo root for the in-tree primitives and `speech` service.

- One-time host setup (installs ROS 2 runtime deps and the systemd-owned Zenoh router):

  ```bash
  sudo bash robots/jaka-mini-o6/setup-native-boot.sh
  ```

  The ROS 2 runtime also needs `ros-humble-rclpy` and `ros-humble-rmw-zenoh-cpp`; install them if missing.

- Camera C++ build deps (native Orbbec driver) — once per machine, needs sudo: run the Orbbec camera primitive's `scripts/install_deps.sh` (see that package's README).

- Secrets in `robots/jaka-mini-o6/.vlmkey` (copy `.vlmkey.example`): `VLM_BASE_URL` / `VLM_API_KEY` / `VLM_MODEL` for Pilot and the pick skill; optional Tencent speech keys.

- Meshes: `bash robots/jaka-mini-o6/scripts/fetch_meshes.sh` once `config/assets.yaml` is filled in (needed by `robot_state_publisher`/RViz).

- First-time build: `bash robots/jaka-mini-o6/build.sh`.

## Build

```bash
bash robots/jaka-mini-o6/build.sh
```

Run it from the main repo root (or from this directory; the script locates the root from its own path). It exports `ROBONIX_SOURCE_PATH` (default: repo root) and `RBNX_CODEGEN_PYTHON`, prepares the deployment venv at `robots/jaka-mini-o6/.venv` (grpcio 1.80.0 / protobuf 6.33.6 / grpcio-tools 1.76.0, `--system-site-packages` so system `rclpy` is visible), then runs `rbnx build --no-update-check -f robots/jaka-mini-o6/robonix_manifest.yaml` from the repo root, so builds stay offline. `jaka_arm` and `o6_hand` build directly from `primitives/arm/jaka_mini` and `primitives/hand/linker_o6`; the other main-repo packages build from their `${ROBONIX_SOURCE_PATH}/...` paths, and the url-based `jaka` skill is fetched into `robots/jaka-mini-o6/rbnx-boot/cache/`.

> **Camera build note (native):** the Orbbec driver colcon-builds the vendored `OrbbecSDK_ROS2`, which needs ROS 2 C++ deps absent from this Jetson's minimal `/opt/ros/humble`. Install them once with `install_deps.sh`; the arm + hand stack builds without them.

## Boot

```bash
# standard entry — sources .vlmkey, owns the Zenoh router, boots
# robots/jaka-mini-o6/robonix_manifest.yaml
bash robots/jaka-mini-o6/start.sh

# bare boot (requires .vlmkey vars in the shell and a running Zenoh router)
export ROBONIX_SOURCE_PATH="$(pwd)"
source robots/jaka-mini-o6/.vlmkey
rbnx boot -f robots/jaka-mini-o6/robonix_manifest.yaml

# offline / pinned cache: skip the pre-boot per-package `git fetch`
rbnx boot --no-update-check -f robots/jaka-mini-o6/robonix_manifest.yaml
```

The manifest's `env:` block sets `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION: rmw_zenoh_cpp`, and puts `robots/jaka-mini-o6/.venv/bin` on `PATH` (expanded from `${ROBONIX_SOURCE_PATH}`). Invoke from the repo root with the manifest path relative to it: rbnx resolves `rbnx-boot/`, `logs/`, the manifest's `soma.yaml` and package paths from the manifest's own directory (`robots/jaka-mini-o6/`).

**Safety gate.** `jaka_arm.config.motion_enabled: true` gates arm motion; while false, arm motion commands are rejected and only feedback/metadata are published. The hand opens/releases on shutdown through `o6_hand`'s transport stop path, before `jaka_arm` returns to `shutdown_home_joints` (reverse manifest stop order). For read-only bring-up or after moving the cell, set `motion_enabled: false`, boot to verify feedback and estop, then re-enable.

The pre-boot freshness check only *reports*; it never pulls. When it marks a package behind, run `rbnx update` (needs network) before booting.

## Acceptance record

| stage             | command                                                                                                                                                                                 | expected                                                                                                                  |
| ----------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------------------------------------------------------------------------------------------- |
| static            | `bash robots/jaka-mini-o6/build.sh`                                                                                                                                                     | all packages built; codegen uses the deploy venv interpreter                                                              |
| unit              | `cd primitives/arm/jaka_mini && .venv/bin/python -m unittest discover -s jaka_arm/tests -t .` and `cd primitives/hand/linker_o6 && .venv/bin/python -m unittest discover -s tests -t .` | tests pass                                                                                                                |
| read-only body    | `motion_enabled: false`, `bash robots/jaka-mini-o6/start.sh`                                                                                                                            | `joint_states` has 6 arm joints; `hand/info` answers 6 axes; `hand/get_state`/`state_joint` stream; no second jkrc client |
| hand move         | enable motion, `hand/move_joint`                                                                                                                                                        | named-axis moves execute; out-of-range/unknown/empty/dup rejected with a reason                                           |
| arm + hand health | move a finger, watch `joint_states`/vitals                                                                                                                                              | arm feedback keeps streaming; body state NORMAL                                                                           |
| single joint      | small joint delta on `joint_command`                                                                                                                                                    | joints follow, limits hold, estop works                                                                                   |
| camera            | `bash robots/jaka-mini-o6/start.sh`, `rbnx caps -v`                                                                                                                                     | `orbbec_camera` ACTIVE; `camera/rgb` streams 1280×720                                                                     |
| pick (dry)        | set VLM + homography, `jaka_pick {object}` before enabling motion                                                                                                                       | detect + geometry resolve; motion times out with the `motion_enabled` hint                                                |
| pick (live)       | motion enabled, calibrated                                                                                                                                                              | arm descends on the detected object, hand closes, lifts                                                                   |
| shutdown          | Ctrl-C                                                                                                                                                                                  | hand opens first, then arm returns to `shutdown_home_joints` (all-zeros), motion stops, arm powered off, logs clean       |

Fill in the robot revision, Robonix commit (`git -C <robonix> rev-parse HEAD`) and measured readings here after acceptance.

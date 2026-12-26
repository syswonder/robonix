# Dobot Nova2 · Robonix deployment

[Device integration matrix (Chinese)](docs/DEVICE_INTEGRATION-zh.md) · [Interfaces and acceptance checks](docs/ACCEPTANCE-zh.md) · Version `0.3.0`.

English | [简体中文](README-zh.md)

Use `rbnx chat` to inspect and enable Nova2, operate a TG-9801 gripper, and perform visual pick/place using an Orbbec USB camera. The arm uses TCP/IP; the gripper uses a host USB–RS485 adapter. The current Nova2 deployment requires neither ROS 2 nor Docker.

![Dobot Nova2](assets/robot.jpg)

## Workspace layout

Version `0.3.0` separates robot-owned deployment assets from four independent remote algorithm packages:

```text
~/robot-dobot-nova2/
  primitives/                 nova2_arm, tg9801_gripper, orbbec_camera
  config/                     Actual workcell, calibration, ready pose, destinations, profiles
  model/                      Nova2 URDF and meshes
  robonix_manifest.yaml        Bindings and system components
  rbnx-boot/                   Runtime journals and logs (Git-ignored)
```

Arm manipulation, grasp planning and pick are in the main Robonix checkout. Detection is fetched into `rbnx-boot/cache/object_detect_for_arm` by `rbnx build`. [components.lock.yaml](components.lock.yaml) records package identities.

| Package        | Repository                                                                                            |
| -------------- | ----------------------------------------------------------------------------------------------------- |
| Detection      | [service-object-detect-for-arm-rbnx](https://github.com/syswonder/service-object-detect-for-arm-rbnx) |
| Grasp planning | [service-grasp-planning-rbnx](https://github.com/syswonder/service-grasp-planning-rbnx)               |
| Arm motion     | [service-arm-manipulation-rbnx](https://github.com/syswonder/service-arm-manipulation-rbnx)           |
| Pick skill     | [skill-pick-rbnx](https://github.com/syswonder/skill-pick-rbnx)                                       |

[Configuration](docs/CONFIGURATION-zh.md) · [Architecture, Chinese](docs/ARCHITECTURE-zh.md)

## Prerequisites

The installer restores Hub assets and runs `rbnx build` against this deployment manifest.

Validated environment: Ubuntu 22.04 x86-64 / WSL2, Robonix `1.1.0-beta.1`, controller firmware `3.5.8.5` using Dobot V3. Install Robonix CLI/system components, code generation tools, `uv` and Python 3.11:

```bash
rbnx --version
rbnx path robonix-api
uv python install 3.11
cd "$ROBONIX_SOURCE_PATH/robots/dobot-nova2"
bash scripts/install_components.sh
rbnx build -f robonix_manifest.yaml
detector=rbnx-boot/cache/object_detect_for_arm
uv pip install --python "$detector/rbnx-build/venv/bin/python" -r "$detector/requirements-yolo-onnx.txt"
cp -n .env.example .env  # Do not overwrite an existing .env
```

Set `VLM_BASE_URL`, `VLM_API_KEY`, and `VLM_MODEL` in `.env`. Use an OpenAI-compatible endpoint supporting image input. Detection defaults to local YOLO. Chat still needs model credentials. VLM detection sends images to the configured endpoint. Python dependencies stay in package-specific virtual environments.

Edit [robonix_manifest.yaml](robonix_manifest.yaml):

| Component          | Check                                                                                                                            |
| ------------------ | -------------------------------------------------------------------------------------------------------------------------------- |
| `nova2_arm`        | TCP/IP development mode, controller `192.168.5.1`, host on the same subnet. V3 ports: 29999/30003/30004                          |
| `tg9801_gripper`   | 115200 baud, Modbus ID 1; current WSL setup uses Windows `COM3`. On Linux, clear `windows_port` and use the actual serial device |
| `orbbec_camera`    | Serial number, capture mode, calibration fingerprint; close calibration software/Viewer first                                    |
| Services and skill | Shared main-repository packages and the external detector; deployment geometry remains under this directory's `config/`          |

WSL requires working Windows executable interop and `powershell.exe`. Camera builds prepare a private SDK environment in `%LOCALAPPDATA%\Robonix-Nova2-Orbbec`. Native Linux requires appropriate Orbbec USB rules and serial permissions.

## Start

```bash
cd "$ROBONIX_SOURCE_PATH/robots/dobot-nova2"
./scripts/boot.sh
```

This loads `.env`, builds missing components and starts the camera, arm, gripper, three services and Chat system components. No separate calibration camera server is required. With model variables already exported, run `rbnx boot --no-update-check` directly from this directory.

Startup connects and reads feedback; it does not enable or move the robot. In another terminal:

```bash
rbnx caps -v
rbnx chat
```

## Manual checks

Wait for each operation to finish:

> Read arm, gripper and camera state without moving.
>
> Open the gripper, wait for completion, then close it without moving the arm.
>
> Enable the arm.
>
> Pick an orange bolt head (橙色螺头). (Current defaults automatically place it in 白盒子, then return home.)
>
> Check whether the task released the object and returned home.

With `auto_place: true` in [grasp_profiles.yaml](config/manipulation/grasp_profiles.yaml) under `profiles.tabletop.execution`, one pick places at `default_place_destination: 白盒子`, confirms release and returns home. Do not add another place or home. Failure, cancellation or uncertainty stops the sequence.

For separate commands, set `auto_place: false` while idle and empty, restart the deployment and open a new chat. Try “Pick an orange bolt head”, “Place the held object in 白盒子”, then “Return home”, waiting for success after each step. Individual requests cannot override the switch. Update calibration, tool, taught joints and destinations for a different installation.

Guides in Chinese: [Device integration](docs/DEVICE_INTEGRATION-zh.md), [Grasp settings](docs/GRASP_CONFIGURATION-zh.md), [Primitive fields](docs/PRIMITIVE_CONTRACTS-zh.md).

Read-only helpers can use a package virtual environment:

```bash
primitives/nova2_arm/rbnx-build/venv/bin/python scripts/check_grasp.py --action status
```

## Configuration

| Setting                                                                | File                                                           |
| ---------------------------------------------------------------------- | -------------------------------------------------------------- |
| Connections, providers, detector backend                               | [robonix_manifest.yaml](robonix_manifest.yaml)                 |
| Named poses, calibration paths, destinations, workspace, speed ceiling | [workcell.yaml](config/manipulation/workcell.yaml)             |
| Approach distance, speeds, axis offset, verification/recovery          | [grasp_profiles.yaml](config/manipulation/grasp_profiles.yaml) |
| Planar mapping and taught grasp height                                 | [calibration.json](config/grasp/calibration.json)              |
| Taught joint positions                                                 | [ready_pose.json](config/grasp/ready_pose.json)                |
| Destination XY and release heights                                     | [place_locations.json](config/grasp/place_locations.json)      |

Current policy: planar vertical pick, 200 mm approach, 15% travel speed, 10% approach/retreat speed, −45° installation offset, measured tool feedback and no automatic retries. Nova2 keeps the controller-native backend with `endpoint_only` checking; it does not provide obstacle avoidance.

The shared stack also implements horizontal, RGB-D, wrist-camera and hand-posture policies. These require matching primitives, models and calibration. Do not enable model-based trajectory execution on this robot until its tool/workcell collision model is complete.

## Shutdown and troubleshooting

```bash
rbnx shutdown -f robonix_manifest.yaml
```

Ctrl+C also stops the deployment. Logs are under `rbnx-boot/logs/`. Pick keeps no task journal. After a restart, it checks the live tool load and does not resume interrupted actions.

Check control mode/enabling/alarms if commands do not move the arm. Check camera ownership, capture mode and fingerprint on camera errors. Check serial port, A/B, power and measured status for gripper errors. Candidate rejection reasons are recorded in task status.

Nova2 opts into `profiles.tabletop.execution.auto_enable_arm: true` with `arm_enable_timeout_s: 10.0`. Each pick inspects live state; ready enabled arms skip both the preparation RPC and enable primitive. Only a disabled stationary fault-free arm is enabled once through the optional generic arm/enable adapter. Shared-package default is false. No automatic fault clearing, power-on, mode changes or mid-task re-enabling. Restart after changing configuration and use a new request_id.

See [vision backend configuration](docs/VISION_BACKENDS-zh.md) for YOLO/VLM selection, model paths, class aliases and ROI settings.

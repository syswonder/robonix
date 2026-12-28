# robot-agilex-piper

![Piper setup (RK3588 example)](assets/robot.jpg)

Photo source: [robot-agilex-piper-rk3588](https://github.com/syswonder/robot-agilex-piper-rk3588), assets/promo/01.jpg (commit eb3db9c).

Deploy workspace for the **AgileX Piper arm + Orbbec Dabai DCW** vertical-grasp pipeline on [Robonix](https://github.com/syswonder/robonix).

This branch keeps the `pick_ok` package shape:

- `primitive:` `orbbec_camera`, `piper_ctl`, `piper_description`
- `service:` `llm_detect`, `grasp_pose`, `roboarm_ik`
- `skill:` `pick`

Compared with the older `main` branch deploy, this variant uses `grasp_pose` and `roboarm_ik` instead of `yolo_grasp` and `piper_moveit`, and all remote packages now point at the `syswonder` organization.

## Repository Layout

- `robonix_manifest.yaml`: top-level deploy manifest; defines package order, upstream repos, runtime config, and catalog metadata.
- `soma.yaml`: robot body description served by `robonix-soma`.
- `soma_config.local.yaml`: local soma runtime config.
- `urdf/`: Piper URDF used by Soma, with checksums for the downloadable meshes.
- `tools/`: 2D hand-eye calibration utilities for this vertical-grasp pipeline.
- `patches/`: optional Piper SDK patch for draining stale CAN feedback backlog.
- `stop.sh`: shuts down the processes started from this body manifest.

## Package Set

| Role      | Instance name       | Upstream repo                              | Purpose                                                                                                       |
| --------- | ------------------- | ------------------------------------------ | ------------------------------------------------------------------------------------------------------------- |
| primitive | `orbbec_camera`     | `primitives/camera/orbbec`                 | Wrist RGBD camera provider; vertical mode disables depth usage in downstream grasping.                        |
| primitive | `piper_ctl`         | `primitives/arm/agilex_piper`              | CAN-backed Piper arm driver; publishes joint state, arm status, end pose, and accepts position commands.      |
| primitive | `piper_description` | `primitives/description/robot_description` | Publishes the Piper TF / URDF view used by the rest of the stack.                                             |
| service   | `llm_detect`        | `syswonder/service-object-detect-rbnx`     | VLM/LLM-based 2D object detection on the wrist RGB image.                                                     |
| service   | `grasp_pose`        | `syswonder/service-grasp-pose-rbnx`        | Projects the 2D detection result into an `arm/base_link` top-down grasp pose using the calibrated homography. |
| service   | `roboarm_ik`        | `syswonder/service-roboarm-ik-rbnx`        | Executes reset / teach-safe / execute-grasp manipulation actions.                                             |
| skill     | `pick`              | `syswonder/skill-pick-vertical-grasp-rbnx` | User-facing Robonix skill that orchestrates the whole pick pipeline.                                          |

The camera, arm and Robot Description use main-repository paths. The remote detection, grasp-pose, IK and pick packages retain their existing branch references pending their own migrations.

## Runtime Flow

A typical grasp request goes through this chain:

```text
pilot / executor
  -> pick.pick(object_name)
  -> llm_detect.detect_object      # RGB image -> object bbox
  -> grasp_pose.grasp_request      # bbox -> grasp pose in arm/base_link
  -> roboarm_ik.execute_grasp      # IK + motion sequence + gripper action
  -> piper_ctl                     # sends the actual command to the real arm
```

Important runtime properties of this deploy:

- `llm_detect` runs in **vertical-grasp mode** with `skip_depth=true`.
- `grasp_pose` uses `rbnx-boot/hand-eye-data/2d_homography.npy` and `default_desktop_height` to recover the final grasp target.
- `pick` is still **lazy-activated**: it is initialized during boot and activated on the first tool call.

## Quick Start

### 1. Prepare environment variables

Install ROS Humble, `robot_state_publisher` and `rmw_fastrtps_cpp`. The deployment selects Fast DDS for its ROS components. Follow the [shared Orbbec setup](../../primitives/camera/orbbec/README.md) to install the DaBai DCW driver and set `ORBBEC_ROS_SETUP`. Copy `.env.example` to `.env` in the body directory, fill in the model endpoint values, and export them before building or starting. Git ignores `.env`. You can also set the variables in your shell.

```bash
export ORBBEC_ROS_SETUP=/path/to/orbbec_ws/install/local_setup.bash
export VLM_BASE_URL=...
export VLM_API_KEY=...
export VLM_MODEL=...
export PILOT_MODEL=...
```

### 2. Bring CAN up if needed

If `auto_can_setup: false` stays unchanged, prepare the CAN interface before booting real hardware.

### 3. Boot the stack

Place the robot's measured 2D calibration file at `rbnx-boot/hand-eye-data/2d_homography.npy` in the body directory.

```bash
export ROBONIX_SOURCE_PATH="$(git rev-parse --show-toplevel)"
export RMW_IMPLEMENTATION=rmw_fastrtps_cpp
rbnx build -f "$ROBONIX_SOURCE_PATH/robots/agilex-piper-pick/robonix_manifest.yaml"
rbnx boot -f "$ROBONIX_SOURCE_PATH/robots/agilex-piper-pick/robonix_manifest.yaml"
```

### 4. Stop the stack

```bash
bash "$ROBONIX_SOURCE_PATH/robots/agilex-piper-pick/stop.sh"
```

## Calibration and Ops Notes

The shared Robot Description consumes six real arm joints on /joint_states. piper_ctl publishes this optional feedback alongside its legacy feedback topic; gripper TF and actual coordinates must be verified on the robot. The default vertical-grasp service chain continues to use the existing IK service.

See the [migration TODOs](TODO.md) for hand-eye calibration and object detection validation.

### 2D hand-eye calibration

The manifest gives `grasp_pose` the path to the measured 2D homography and `roboarm_ik` the path to the six-joint URDF. Run the calibration tools from this body directory.

- collect / compute with `python3 tools/calibrate_handeye_2d.py`
- verify with `python3 tools/test_handeye_2d.py --z -0.19 --orientation-mode vertical`

See [`tools/README.md`](./tools/README.md) for the full workflow.

### Piper SDK CAN backlog patch

If Piper feedback topics become increasingly stale over time, apply the optional patch under:

- [`patches/piper_sdk_can_drain_latest`](./patches/piper_sdk_can_drain_latest/README.md)

It drains accumulated CAN frames and keeps only the latest frame per arbitration id.

## Model assets

The URDF and Xacro stay in Git. Run `bash scripts/fetch_assets.sh` from this directory if a consumer needs visual or collision meshes. MoveIt runs the fetch during its build. See [Piper model resources](urdf/README.md) for the source revision and checksums.

## Catalog Metadata

This deploy manifest now includes a `catalog` block so it is ready for catalog-facing tooling:

- `catalog.name`: `robonix.robot.agilex.piper_grasp`
- `catalog.version`: `0.2.0`
- tags cover robot / deploy / manipulation / perception / grasp

The catalog description intentionally reflects the **current `pick_ok` package set**, not the older `main`-branch `yolo_grasp + piper_moveit` deploy shape.

## References

- [`robonix_manifest.yaml`](./robonix_manifest.yaml)
- [`soma.yaml`](./soma.yaml)
- [`tools/README.md`](./tools/README.md)
- Robonix framework: `https://github.com/syswonder/robonix`

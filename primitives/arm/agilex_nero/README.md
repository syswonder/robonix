# nero_arm

Robonix primitive driver for the AgileX Nero 7-DOF robotic arm. Controls a single arm over CAN via `pyAgxArm` and exposes the standard `robonix/primitive/arm/*` capabilities (joint/Cartesian commands, state feedback, gripper, lifecycle).

Capability contract summary: [`CAPABILITY.md`](./CAPABILITY.md).

______________________________________________________________________

## Runtime Environment and Dependencies

### System and Hardware

| Item        | Requirement                                                               |
| ----------- | ------------------------------------------------------------------------- |
| Arm         | AgileX Nero (7 joints)                                                    |
| CAN         | Linux SocketCAN; the interface must be created and `UP` before `CMD_INIT` |
| ROS 2       | Jazzy (`scripts/start.sh` defaults to `ROS_DISTRO=jazzy`)                 |
| Robonix CLI | `rbnx` (build / boot / codegen)                                           |

### Python Packages

| Package                     | Purpose                                                       |
| --------------------------- | ------------------------------------------------------------- |
| `pyAgxArm`                  | Low-level arm SDK (CAN communication, motion, state)          |
| `rclpy` + Robonix ROS 2 IDL | Generated and sourced by `colcon build` in `scripts/build.sh` |
| `robonix-api`               | Robonix provider runtime (`rbnx path robonix-api`)            |

`pyAgxArm` must be installed into the current Python environment following AgileX's official instructions; this primitive's `package_manifest.yaml` does not declare pip dependencies, so verify before deployment:

```bash
python3 -c "from pyAgxArm import AgxArmFactory; print('pyAgxArm OK')"
```

### CAN Interface Example

```bash
# Set can0 to 1Mbps and bring it up (use the bitrate required by your hardware)
sudo ip link set can0 type can bitrate 1000000
sudo ip link set can0 up
ip link show can0
```

The `can_channel` in the manifest must match the interface name above (e.g. `can_piper`, `can0`).

______________________________________________________________________

## Build and Deployment

Run from the Robonix project root or this package directory:

```bash
# Generate MCP / ROS2 bindings and build the IDL
rbnx build primitives/nero_arm

# Or start the full stack via the manifest
rbnx boot
```

The build script [`scripts/build.sh`](./scripts/build.sh) will:

1. Run `rbnx codegen -p <pkg> --mcp --ros2`
2. Run `colcon build` under `rbnx-build/codegen/ros2_idl`

The start script [`scripts/start.sh`](./scripts/start.sh) sources the ROS 2 and IDL overlay, then runs `python3 -m nero_arm.main`.

After modifying primitive code or capability definitions, re-run `rbnx build`, then `rbnx boot` (or restart the primitive process).

______________________________________________________________________

## Configuration (config)

Fill in `config` under the primitive instance in `robonix_manifest.yaml`. See [`config.spec`](./config.spec) for full details.

### CAN and Firmware

| Key                | Type   | Default     | Description                                                                                |
| ------------------ | ------ | ----------- | ------------------------------------------------------------------------------------------ |
| `can_channel`      | string | `can0`      | SocketCAN channel name; must be available before init                                      |
| `can_interface`    | string | `socketcan` | Passed to `pyAgxArm.create_agx_arm_config()`                                               |
| `firmware_version` | string | `default`   | Firmware: `default` / `v111` / `v112` / `v120` (aliases such as `1.10` are also supported) |
| `speed_percent`    | int    | `50`        | Motion speed percentage set after connecting, range 1–100                                  |

### Power-on and Startup Pose

| Key                        | Type    | Default                     | Description                                                                  |
| -------------------------- | ------- | --------------------------- | ---------------------------------------------------------------------------- |
| `enable_on_init`           | bool    | `false`                     | When `true`, enable all joints during init and wait for `arm_status=normal`  |
| `connect_timeout_s`        | float   | `30.0`                      | Timeout (seconds) for waiting for enable/recovery when `enable_on_init=true` |
| `startup_joint_pose`       | list[7] | —                           | Optional; after init completes, `move_j` to this joint pose (radians)        |
| `startup_motion_timeout_s` | float   | same as `connect_timeout_s` | Startup joint motion timeout                                                 |

**Recommendation**: in production, usually set `enable_on_init: true` and configure a safe `startup_joint_pose`, so the arm is not left in an arbitrary pose after power-on.

When `enable_on_init: false`, the **first** `joint_command` / `pos_command` / `linear_pos_command` / `gripper_command` will automatically trigger enabling.

### Frames and Joint Naming

| Key                 | Type    | Default             | Description                                                                 |
| ------------------- | ------- | ------------------- | --------------------------------------------------------------------------- |
| `joint_name_prefix` | string  | `""`                | Joint name prefix, e.g. `left_` → `left_joint1`…`left_joint7`               |
| `reference_frame`   | string  | `<prefix>base_link` | Base frame used in `end_pose` / `pos_command` documentation                 |
| `tcp_offset`        | list[6] | all zeros           | TCP offset relative to the flange `[x,y,z,roll,pitch,yaw]` (meters/radians) |

### End Effector

| Key        | Type   | Default | Description                                                                                               |
| ---------- | ------ | ------- | --------------------------------------------------------------------------------------------------------- |
| `effector` | string | `""`    | When non-empty, initialize the gripper after connecting. Supported: `agx_gripper`, `revo2`, `revo2_touch` |

When `effector` is not configured, the `gripper_command` topic is not registered.

### State Publishing

| Key                     | Type   | Default         | Description                                                                                            |
| ----------------------- | ------ | --------------- | ------------------------------------------------------------------------------------------------------ |
| `publish_rate_hz`       | float  | `50.0`          | Publish rate for `joint_states` / `end_pose`                                                           |
| `tf_joint_states_topic` | string | `/joint_states` | Additionally publishes JointState for `robot_state_publisher`; may be the same as `joint_states_topic` |

### ROS Topic Overrides

When unspecified, topic names default to the manifest **instance name** as prefix (e.g. instance `left_arm` → `/left_arm/joint_states`).

| Key                        | Default example                  |
| -------------------------- | -------------------------------- |
| `joint_states_topic`       | `/<instance>/joint_states`       |
| `joint_command_topic`      | `/<instance>/joint_command`      |
| `pos_command_topic`        | `/<instance>/pos_command`        |
| `linear_pos_command_topic` | `/<instance>/linear_pos_command` |
| `end_pose_topic`           | `/<instance>/end_pose`           |
| `gripper_command_topic`    | `/<instance>/gripper_command`    |

### Configuration Example

```yaml
# robonix_manifest.yaml snippet
primitive:
  - name: left_arm
    path: ./primitives/nero_arm
    config:
      can_channel: can_piper
      can_interface: socketcan
      firmware_version: v120
      speed_percent: 50
      enable_on_init: true
      startup_joint_pose: [-0.05, 1.47, -0.04, 0.06, -0.00, -0.20, 0.04]
      effector: agx_gripper
      joint_name_prefix: left_
      reference_frame: left_base_link
      joint_states_topic: /left_arm/joint_states
      joint_command_topic: /left_arm/joint_command
      pos_command_topic: /left_arm/pos_command
      linear_pos_command_topic: /left_arm/linear_pos_command
      end_pose_topic: /left_arm/end_pose
      gripper_command_topic: /left_arm/gripper_command
      tf_joint_states_topic: /joint_states
```

______________________________________________________________________

## Communication Interface

### Robonix Capability Contracts

| Contract ID                                | Mode      | Message Type                 | Description                                                                      |
| ------------------------------------------ | --------- | ---------------------------- | -------------------------------------------------------------------------------- |
| `robonix/primitive/arm/driver`             | RPC       | `lifecycle/srv/Driver.srv`   | Lifecycle: `CMD_INIT` / `CMD_SHUTDOWN`                                           |
| `robonix/primitive/arm/joint_states`       | topic_out | `sensor_msgs/JointState`     | Continuous joint angle feedback                                                  |
| `robonix/primitive/arm/end_pose`           | topic_out | `geometry_msgs/Pose`         | Continuous TCP pose (in `reference_frame`)                                       |
| `robonix/primitive/arm/joint_command`      | topic_in  | `sensor_msgs/JointState`     | Joint-space target                                                               |
| `robonix/primitive/arm/pos_command`        | topic_in  | `geometry_msgs/Pose`         | Cartesian target (internal IK, `move_p`)                                         |
| `robonix/primitive/arm/linear_pos_command` | topic_in  | `geometry_msgs/Pose`         | Straight-line Cartesian target (`move_l`)                                        |
| `robonix/primitive/arm/gripper_command`    | topic_in  | `std_msgs/Float64MultiArray` | Gripper: `data[0]`=opening width (m), `data[1]`=force (N, optional, default 1.0) |

Capability definition files are under [`capabilities/`](./capabilities/).

### joint_command Format

- **Format A**: 7 unnamed `position` values, ordered joint1…joint7 (radians)
- **Format B**: named joints, names must match `{joint_name_prefix}joint1` … `{joint_name_prefix}joint7`

Only the `position` field is used; `velocity` / `effort` are ignored.

### pos_command / linear_pos_command

- Message is `geometry_msgs/Pose`: position in meters, orientation as unit quaternion `(x,y,z,w)`
- Internally converted to `[x,y,z,roll,pitch,yaw]`, then `move_p` / `move_l` is called
- Motion completion criterion: joint angle error ≤ 0.05 rad or TCP position error ≤ 5 mm (see `arm_driver.py`)

### Reference Frame and TCP Axis Convention

`end_pose` and Cartesian commands are expressed in the configured `reference_frame` (base link).

Nero **TCP array** (consistent with `grasp_test` / the skill layer):

| Index | Axis     | Direction                                            |
| ----- | -------- | ---------------------------------------------------- |
| 0     | up       | up                                                   |
| 1     | backward | backward (**increasing y is backward**, not forward) |
| 2     | right    | right                                                |

When configuring or debugging Cartesian targets, always interpret them according to this convention; otherwise `no_ik` or collisions are likely.

______________________________________________________________________

## Lifecycle and Safety

```
CMD_INIT  → connect CAN → (optional) enable → (optional) startup_joint_pose → start publishing state
CMD_SHUTDOWN → electronic e-stop → disable → disconnect CAN
```

- **`enable_on_init: false`**: automatically enabled before the first motion command; suitable for debugging, but note the arm may not be enabled before the first command.
- **`CMD_SHUTDOWN`**: calls `emergency_stop()`, then `disable()` and `disconnect()`; see [`scripts/stop.sh`](./scripts/stop.sh) for the stop hook.
- Motion commands are executed serially at the driver layer (global lock); concurrent commands queue up.
- **Error propagation**: exceptions inside callbacks such as `joint_command` / `pos_command` are only logged (`log.error`) and **do not** raise a fault to the Robonix skill. If the upper layer only subscribes to topics and does not watch primitive logs, it may appear as "timed out without reaching target".

______________________________________________________________________

## Dual-Arm Deployment

Instantiate a separate `nero_arm` in the manifest for each arm on its own CAN connection, distinguishing:

- `can_channel`
- `joint_name_prefix` / `reference_frame`
- each topic name

Both instances can publish **partial** joint updates to the same `tf_joint_states_topic` (e.g. `/joint_states`), so URDF + `robot_state_publisher` can merge the TF.

______________________________________________________________________

## arm_status Fault Codes

The driver checks the controller's `arm_status` before and after motion:

| Code   | Name           | Description                               |
| ------ | -------------- | ----------------------------------------- |
| `0x00` | normal         | Normal                                    |
| `0x01` | e-stop         | E-stop; will attempt `recover_faults()`   |
| `0x02` | no_ik          | IK failed, target unreachable             |
| `0x03` | singularity    | Singularity                               |
| `0x04` | joint_limit    | Joint limit                               |
| `0x06` | brake_not_open | Brake not released (transient; will wait) |
| `0x07` | collision      | Collision detected                        |

Common handling:

1. **`no_ik`**: target TCP too far, unreachable orientation, or wrong axis interpretation; first verify the current TCP with `end_pose` or the `before/after` in the log, then adjust in small steps.
2. **`e-stop` / `collision`**: clear the physical e-stop or obstacle, then re-init or send the next command (the driver will attempt recovery).
3. **CAN unreachable**: check `ip link`, cabling, bitrate, and the `can_channel` config.

______________________________________________________________________

## Usage Notes

1. **CAN before boot**: if the CAN interface is not `UP`, init fails and returns `Deferred` / a connection error.
2. **Firmware version**: `firmware_version` must match the firmware actually on the arm, otherwise behavior will be abnormal.
3. **startup pose**: `startup_joint_pose` must be a safe, collision-free joint pose; a failed init makes the whole primitive unavailable.
4. **Gripper**: configure `effector` when grasping is needed; otherwise the `gripper_command` topic does not exist.
5. **tcp_offset**: if the tool length is not represented in the SDK/URDF, compensate here; do not stack it on top of a hand-eye calibration offset.
6. **Debugging tools**: for joint/TCP verification independent of Robonix use [`tools/grasp_test`](../../tools/grasp_test/README.md); for calibration use [`tools/camera_arm_calib`](../../tools/camera_arm_calib/README.md).
7. **Rebuild after changes**: after changing `capabilities/`, `config.spec`, or Python code, run `rbnx build primitives/nero_arm` and restart.

______________________________________________________________________

## Related Files

| File                                                 | Description                                         |
| ---------------------------------------------------- | --------------------------------------------------- |
| [`config.spec`](./config.spec)                       | Configuration specification (machine-readable)      |
| [`package_manifest.yaml`](./package_manifest.yaml)   | Package metadata and capability list                |
| [`nero_arm/main.py`](./nero_arm/main.py)             | Provider entry point, topic registration, callbacks |
| [`nero_arm/arm_driver.py`](./nero_arm/arm_driver.py) | pyAgxArm wrapper and motion/state logic             |
| [`CAPABILITY.md`](./CAPABILITY.md)                   | Capability description (English summary)            |

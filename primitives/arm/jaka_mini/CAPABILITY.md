# jaka_arm capability notes

JAKA Mini 6-DOF arm (jkrc SDK over TCP), shared by the TG-9801 and LinkerHand O6 deployments. Provider ID is the deploy instance `name` (default `jaka_arm`). The primitive owns the controller's single jkrc session and its global RS485 signal table; end effectors (for example the TG-9801 gripper, provider `jaka_gripper` in `primitives/gripper/tg9801`) are separate primitives that consume the internal `robonix/primitive/jaka/rs485` transport documented below. This package contains only the arm provider and that transport.

## JAKA SDK

The provider links the JAKA official Python SDK **pyV2.1.7.0**, which is not committed. Download the Linux aarch64 SDK from https://www.jaka.com/download and place `jkrc.so` and `libjakaAPI.so` in `jaka_arm/jaka_sdk/aarch64-linux-gnu/` before building and running.

## Frames and units

- **Base frame** is fixed (stationary arm) and is written to the `joint_states` header (`config.base_frame`, default `world`). It must match the root link of the deployment URDF in `soma.yaml`.
- `end_pose` / `pos_command` carry unstamped `geometry_msgs/Pose` in the **base frame**; positions are the controller's configured TCP pose. The TCP definition lives on the controller (user-configured), not in this package.
- Arm joints are revolute, in **rad**, names `joint_1`..`joint_6`.
- `/jaka/joint_states` carries the six arm joints only. `gripper_joint` is no longer published; gripper opening/contact/motion come from the standard `robonix/primitive/gripper/*` contracts served by `jaka_gripper`.

## Capabilities

| contract                              | dir | topic                 | notes                                                                                        |
| ------------------------------------- | --- | --------------------- | -------------------------------------------------------------------------------------------- |
| `robonix/primitive/arm/joint_states`  | out | `/jaka/joint_states`  | reliable; `position[]` populated, `velocity/effort` empty                                    |
| `robonix/primitive/arm/end_pose`      | out | `/jaka/end_pose`      | ~50 Hz, base frame                                                                           |
| `robonix/primitive/arm/joint_command` | in  | `/jaka/joint_command` | **position-only write**; arm joints only; `velocity/effort` ignored, speed comes from config |
| `robonix/primitive/arm/pos_command`   | in  | `/jaka/pos_command`   | IK on provider: linear move, falls back to controller IK + joint move                        |

## Pick-stack arm contracts

These MCP contracts let the generic pick services drive the arm without vendor code. Poses are SI, in the controller base frame, reported as `base`.

| contract                                     | payload                                                                                                                                |
| -------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------- |
| `robonix/primitive/arm/state_snapshot`       | `pose`, `joints_rad`, `stationary`, `enabled`, `ready`, `faults`                                                                       |
| `robonix/primitive/arm/arm_capabilities`     | `frame_id`, `native_pose_move`, `native_linear_move`, `stop`, `ensure_enabled`, `execute_trajectory`                                   |
| `robonix/primitive/arm/check_pose`           | request `{pose}`; controller IK + joint limits, no motion                                                                              |
| `robonix/primitive/arm/native_move_pose`     | request `{pose, path, speed_scale}`; `free` = IK + joint move, `linear` = strict Cartesian (no IK fallback); returns `{run_id, state}` |
| `robonix/primitive/arm/native_move_joints`   | request `{joints_rad, speed_scale}`; returns `{run_id, state}`                                                                         |
| `robonix/primitive/arm/native_motion_status` | request `{operation_id}`; returns `{state, message}`                                                                                   |
| `robonix/primitive/arm/stop_motion`          | returns `{stopped}` after `motion_abort` + measured stillness                                                                          |
| `robonix/primitive/arm/ensure_enabled`       | one `enable_robot` request; returns measured enabled/ready                                                                             |

The standard arm gRPC RPCs are also served: `arm/info`, `arm/get_state` (measured pose, joints, drive/fault/motion state and acquisition time), `arm/solve_ik`, `arm/enable`, `arm/stop`, `arm/move_pose` (+ `status`/`cancel`) and `arm/move_joints` (+ `status`/`cancel`). `CONTROLLER_PTP` and `CARTESIAN_LINEAR` are the supported path types, and `enable_policy` is `REQUIRED`.

Moves are executed synchronously inside the MCP call; the arm gRPC moves return a `run_id` immediately and complete asynchronously, with status reporting terminal state after the measured controller arrival. The arm no longer waits for fresh gripper feedback before reporting arrival; the gripper primitive refreshes its own state stream.

## Internal RS485 transport

`robonix/primitive/jaka/rs485` (gRPC; IDL `jaka/srv/Rs485.srv`, JSON request and response strings) is provided for end-effector primitives:

| op                 | request                                                      | response                                                                        |
| ------------------ | ------------------------------------------------------------ | ------------------------------------------------------------------------------- |
| `configure`        | `{op, chn, slave_id, baudrate}`                              | `{}` — Modbus RTU master mode + clear signal table                              |
| `clear_signals`    | `{op}`                                                       | `{}`                                                                            |
| `write`            | `{op, payload_hex}`                                          | `{code}` — SDK `send_tio_rs_command` status                                     |
| `read_register`    | `{op, addr, sig_type, retries, wait_add_s?, wait_update_s?}` | `{value}` (16-bit or `null`) — optional wait overrides for faster end effectors |
| `extio_is_running` | `{op}`                                                       | `{running}` — extended-IO Modbus slave status                                   |
| `extio_read_ai`    | `{op, channel, submodule_id?}`                               | `{code, value}` — rounded analog input or `null` on SDK error                   |
| `extio_write_ao`   | `{op, channel, value, submodule_id?}`                        | `{code}` — analog output write status                                           |

The controller permits **one active jkrc session** (a second login makes the first process's joint feedback hang) and its signal table is global. This primitive is that single owner: it configures the channel after `power_on`, serializes bus access, and keeps the single-entry read protocol (`_rd` entry, forced poll, delete after every attempt). Register reads return `BUSY` while an arm motion is active, matching the earlier acquisition suppression.

The extended-IO ops use the controller's analog input/output API and require a gRPC jkrc session: set `sdk_password` (and `sdk_user`) so `connect()` calls `login(1, sdk_user, sdk_password)` instead of the legacy `login()`. With `extio_autostart: true`, `connect()` starts a stopped slave (`extio_submodule_id`, default `1`) through the controller App (`web_user`, `web_password`, bounded by `extio_start_timeout_s`) after `power_on()` and before `enable_robot()`. The defaults (`sdk_password: ""`, `extio_autostart: false`) preserve the legacy session for the fixed-base deployment.

## Command semantics

- `joint_command`: subset of `joint_1..joint_6` allowed; missing arm joints keep their current values. Rejected (logged) while `motion_enabled: false`.
- `pos_command`: quaternion converted to the controller's fixed-XYZ RPY convention (R = Rz·Ry·Rx). Near j5 singularity or linear failure falls back to `kine_inverse` with limit repair.
- Joint targets outside the soft limits are rejected before the SDK call.
- On `CMD_DEACTIVATE` / `CMD_SHUTDOWN` the provider aborts motion; shutdown additionally serves `shutdown_home_joints` (if configured and `motion_enabled`), disables and powers off the arm, then logs out. Because Soma stops packages in reverse manifest order, `jaka_gripper` has already released a held object before the arm homes and powers off.

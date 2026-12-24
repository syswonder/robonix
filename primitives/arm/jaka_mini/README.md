# JAKA Mini arm primitive (`primitives/arm/jaka_mini`)

> Historical note: this package was migrated from the repository `primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx`. That repository name is a leftover; the package contains only the arm provider and the controller RS485 transport (no gripper). The package ID remains `robonix.primitive.jaka.mini.arm_gripper`.

Robonix arm primitive for the fixed-base **JAKA Mini** 6-DOF arm, driven over TCP by the vendor jkrc SDK. It is the shared JAKA Mini arm implementation for both the TG-9801 gripper and LinkerHand O6 deployments, serves the standard `robonix/primitive/arm/*` contracts (ROS 2 topics/services, the pick-stack MCP tools and the standard arm gRPC RPCs), and owns the controller's single jkrc session. End effectors are separate primitives.

The **TG-9801 gripper** lives in its own primitive in this repository: `primitives/gripper/tg9801` (provider `jaka_gripper`). The controller permits one active jkrc session and its RS485 signal table is global, so this package keeps that session and exposes the generic end-channel transport as the internal `robonix/primitive/jaka/rs485` contract instead of carrying gripper contracts or register semantics. `gripper_joint` is no longer published on `/jaka/joint_states`; gripper consumers use the standard gripper contracts.

## ROS 2 contracts

| contract                              | dir | topic                 | notes                                |
| ------------------------------------- | --- | --------------------- | ------------------------------------ |
| `robonix/primitive/arm/joint_states`  | out | `/jaka/joint_states`  | six arm joints (rad), ~50 Hz         |
| `robonix/primitive/arm/end_pose`      | out | `/jaka/end_pose`      | TCP pose, base frame                 |
| `robonix/primitive/arm/joint_command` | in  | `/jaka/joint_command` | position-only write; arm joints only |
| `robonix/primitive/arm/pos_command`   | in  | `/jaka/pos_command`   | Cartesian target; IK on provider     |

## MCP contracts (pick stack)

| contract                                     | notes                                                                                                                      |
| -------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------- |
| `robonix/primitive/arm/state_snapshot`       | measured pose, joints, readiness, faults and motion state                                                                  |
| `robonix/primitive/arm/arm_capabilities`     | static capabilities; poses use the controller base frame (`base`)                                                          |
| `robonix/primitive/arm/check_pose`           | controller IK + joint-limit check, no motion                                                                               |
| `robonix/primitive/arm/native_move_pose`     | synchronous Cartesian move (`free` = IK + joint move, `linear` = strict linear, no IK fallback); returns `{run_id, state}` |
| `robonix/primitive/arm/native_move_joints`   | synchronous joint move; returns `{run_id, state}`                                                                          |
| `robonix/primitive/arm/native_motion_status` | terminal state of a stored `run_id`                                                                                        |
| `robonix/primitive/arm/stop_motion`          | abort + measured stillness                                                                                                 |
| `robonix/primitive/arm/ensure_enabled`       | one enable request + measured enabled/ready                                                                                |

Moves are executed synchronously inside the MCP call. The standard arm gRPC RPCs (`arm/info`, `arm/get_state`, `arm/solve_ik`, `arm/enable`, `arm/stop`, `arm/move_pose` (+ status/cancel), `arm/move_joints` (+ status/cancel)) are served alongside. Frames, units and command semantics are documented in [CAPABILITY.md](CAPABILITY.md); deployment config keys in [config.spec](config.spec).

## Internal RS485 transport

`robonix/primitive/jaka/rs485` (gRPC, JSON request/response envelope) exposes the controller end RS485 channel and the extended-IO analog channels to end-effector primitives:

- `configure`: set the channel to Modbus RTU master mode and clear the global signal table (must run after every controller `power_on`);
- `clear_signals`: remove all signal-table entries;
- `write`: send one raw frame (`payload_hex`) and return the SDK status code;
- `read_register`: one 16-bit register via the single-entry signal-table path, suppressed with `BUSY` while an arm motion is active;
- `extio_is_running`: report whether the controller's extended-IO Modbus slave is running;
- `extio_read_ai`: read one extended-IO analog input (`channel`, optional `submodule_id`), returning `{code, value}`;
- `extio_write_ao`: write one extended-IO analog output (`channel`, `value`, optional `submodule_id`), returning `{code}`.

The arm does not define gripper register semantics; the gripper primitive builds its own Modbus frames and reads registers (or extended-IO channels) through this contract.

## Extended-IO session configuration

The fixed-base JAKA Mini deployment keeps the legacy session by default: leave `sdk_password` empty and connect calls `login()`. For deployments whose gripper uses the controller extended-IO channels (for example the JAKA Lumi), set `sdk_password` (plus `sdk_user`) so connect uses the gRPC session `login(1, sdk_user, sdk_password)`; the extended-IO SDK calls abort on a legacy session. With `extio_autostart: true` and a non-empty `sdk_password`, a stopped extended-IO slave (`extio_submodule_id`, default `1`) is started through the controller App (`web_user` / `web_password`, bounded by `extio_start_timeout_s`) after `power_on()` and before `enable_robot()`. All of these keys default to values that preserve backward compatibility; see [config.spec](config.spec).

## Safety gate

Motion commands (`joint_command` / `pos_command`, the `native_move_*` MCP tools and the arm gRPC motion RPCs) are **rejected** while config `motion_enabled` is false (the default) — only feedback, metadata (`arm_capabilities`, `check_pose`) and the `stop_motion` / `ensure_enabled` tools remain available. Boot read-only first, verify feedback and estop, then enable motion in the deploy manifest. Gripper `motion_enabled` is configured separately in the gripper primitive.

## JAKA SDK binaries

The JAKA SDK binaries are **not committed** (see `.gitignore`). The provider targets the JAKA official Python SDK **pyV2.1.7.0** (`jkrc.so` + `libjakaAPI.so` on aarch64 Linux) from https://www.jaka.com/download (Resource Center → Secondary Development → SDK). Download it yourself and place both files in `jaka_arm/jaka_sdk/aarch64-linux-gnu/` before building and running. `jaka_arm/jaka_sdk/__init__.py` picks the platform directory automatically, and `scripts/build.sh` fails fast with these instructions when the files are missing. JAKA publishes the SDK under the Apache License 2.0; see [NOTICE](NOTICE) and `jaka_arm/jaka_sdk/LICENSE`.

## Build

```bash
rbnx build -p primitives/arm/jaka_mini
```

Creates a package-local venv (`--system-site-packages`, so system rclpy is visible), generates gRPC/MCP/ROS 2 types, and colcon-builds the ROS 2 message overlay that `scripts/start.sh` sources.

## Tests

```bash
.venv/bin/python -m unittest jaka_arm.tests.test_driver jaka_arm.tests.test_rs485 jaka_arm.tests.test_extio_bringup
```

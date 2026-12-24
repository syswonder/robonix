# TG-9801 gripper primitive (`primitives/gripper/tg9801`)

Robonix gripper primitive for the **TG-9801** adaptive two-finger gripper mounted on the JAKA Mini controller's **end RS485L** channel or, with `transport: extio`, on the controller's extended-IO Modbus slave analog channels. It serves the standard `robonix/primitive/gripper/*` contracts over ROS 2, MCP and gRPC.

## Configuration

The main keys are `transport` (`"rs485"` default, or `"extio"`), `submodule_id` (default `1`, used only with `extio`), `publish_joint_states` (default `false`), and `joint_states_topic` (default `/joint_states`). When `publish_joint_states` is true, the primitive also publishes `gripper_joint` (per-finger URDF travel, `opening_width_m / 2`) on `joint_states_topic`; `topics.joint_states` overrides it. See [config.spec](config.spec) for every key.

## One JAKA controller, one jkrc session

The controller permits **one active jkrc session** (a second login makes the first process's joint feedback hang), and the RS485 signal table is global. The `jaka_arm` provider in this repository at `${ROBONIX_SOURCE_PATH}/primitives/arm/jaka_mini` owns that session and serves the internal `robonix/primitive/jaka/rs485` transport. This primitive is a consumer: `config.arm_provider_id` (default `jaka_arm`) selects that provider, and it never imports `jkrc` or logs in itself.

Deploy `jaka_arm` **before** `jaka_gripper` in the manifest. Soma activates primitives in manifest order (so the controller is powered on first) and stops them in reverse order (so the gripper releases a held object before `jaka_arm` homes and powers off).

## Contracts

| contract                                   | transport                         | notes                                                                                             |
| ------------------------------------------ | --------------------------------- | ------------------------------------------------------------------------------------------------- |
| `robonix/primitive/gripper/state`          | ROS 2 topic `/jaka/gripper/state` | `GripperState`: measured gap, holding and jaw motion, one message per acquisition round (~0.3 Hz) |
| `robonix/primitive/gripper/state_snapshot` | MCP                               | cached holding/motion/opening snapshot                                                            |
| `robonix/primitive/gripper/get_state`      | gRPC                              | one measured `GripperState` plus faults                                                           |
| `robonix/primitive/gripper/info`           | ROS 2 service + MCP               | width range, accepted grip forms, speed flags                                                     |
| `robonix/primitive/gripper/grip`           | ROS 2 service + MCP               | adaptive close                                                                                    |
| `robonix/primitive/gripper/open`           | ROS 2 service + MCP               | drive to the open endpoint                                                                        |

`gripper/move` and `gripper/stop` are deliberately absent: the TG-9801 has no verified absolute-width command and no halt command.

## Local contract copies

`capabilities/primitive/jaka/rs485.v1.toml` and `capabilities/lib/jaka/` are kept in this package for consumer-side codegen: the gripper only consumes `robonix/primitive/jaka/rs485`, and the generated gRPC client needs that contract and `jaka/srv/Rs485.srv` as codegen input. They duplicate the definitions in `primitives/arm/jaka_mini`; duplicate-contract warnings during codegen are expected and harmless.

Feedback and metadata stay available with `motion_enabled: false`; `grip` and `open` are rejected. A single register read costs ~1.3 s on the controller's single-entry RS485 signal-table path, so gripper state refreshes at ~0.3 Hz. Register polling is suppressed while an arm motion is active; the cached acquisition timestamp then freezes until the move finishes.

Frames, units and command semantics are documented in [CAPABILITY.md](CAPABILITY.md); deployment config keys in [config.spec](config.spec).

## Build

```bash
rbnx build -p primitives/gripper/tg9801
```

Creates a package-local venv (`--system-site-packages`, so system rclpy is visible), generates gRPC/MCP/ROS 2 types, and colcon-builds the ROS 2 message overlay that `scripts/start.sh` sources.

## Tests

```bash
.venv/bin/python -m unittest discover -s jaka_gripper/tests -t .
```

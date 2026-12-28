# AUBO ARCS Arm Primitive (`primitives/arm/aubo_arcs`)

Robonix primitive for AUBO 6-DOF collaborative arms (`aubo_C3`, `aubo_i5H`, `aubo_i10H`, `aubo_iS7`, and their subtype variants) on an ARCS controller, with an optional two-state gripper on one controller standard digital output. End-effectors on separate buses (such as an RS-485 servo gripper) run as separate primitives alongside this package.

## Supported models and checked controllers

| Model (`RobotConfig.getRobotType`)        | Controller software      | Checked                                                            | Default `max_tcp_step_m` | Default `required_runtime` |
| ----------------------------------------- | ------------------------ | ------------------------------------------------------------------ | ------------------------ | -------------------------- |
| `aubo_C3` / `aubo_C3_*`                   | ARCS                     | sim rehearsal and real-arm runs                                    | `0.4`                    | `""`                       |
| `aubo_i5H` (subtype `10`) / `aubo_i5H_B0` | `0.32.1-rc.54`, `0.32.3` | real-arm reads, commissioning, `wave`, `pick_place` (DO 5 gripper) | `0.6`                    | `"Running"`                |
| `aubo_i10H` (subtype `B0`)                | `5.0.0-alpha.17`         | real-arm reads, calibration, and fruit-picking runs                | `0.6`                    | `""`                       |
| `aubo_iS7` (subtype `B1`)                 | `0.32.3-alpha.44`        | sim rehearsal and real-arm read-only telemetry                     | `0.6`                    | `""`                       |

## Contracts

| Contract                              | Topic                    | Direction                                       |
| ------------------------------------- | ------------------------ | ----------------------------------------------- |
| `robonix/primitive/arm/joint_states`  | `<prefix>/joint_states`  | out: 6 joints, plus optional DO gripper         |
| `robonix/primitive/arm/end_pose`      | `<prefix>/end_pose`      | out: TCP pose, base frame                       |
| `robonix/primitive/arm/pos_command`   | `<prefix>/pos_command`   | in: TCP target (`moveLine` or IK + `moveJoint`) |
| `robonix/primitive/arm/joint_command` | `<prefix>/joint_command` | in: 6 arm joints, or gripper joint only         |

Command topics are subscribed only when `motion_enabled: true`.

## Behaviour

- `INIT` validates configuration only (`expected_model` must match `aubo_C3*`, `aubo_i5H*`, `aubo_i10H*`, or `aubo_iS7*`). `ACTIVATE` connects, checks robot identity, joint limits, TCP offset, and optional gripper output, logs the controller's kinematics parameters, and starts feedback at `poll_hz`.
- A command runs only when the controller is `Running`/`Normal` with the configured `required_runtime`, payload and collision level meet `min_payload_kg` / `min_collision_level`, the arm is stationary with an empty motion queue, and no fault is latched. A command arriving while the previous motion is settling waits up to 1.5 s before being refused.
- Targets must stay inside `workspace` and within step limits. Straight lines are checked by IK at `line_check_points` points; joint motions are checked by forward kinematics at 20 points along the interpolation.
- Completion is measured from feedback (empty queue, stationary joints, target within tolerance). Timeout, mode change, early stop, or lost feedback issues `stopLine` / `stopJoint` and latches a fault.
- A stop counts only after the controller accepts it and the arm stays stationary for 1 s; failed stops are re-sent on every feedback sample.
- Nothing powers the arm on or off, releases brakes, starts the runtime, or changes TCP, payload, speed fraction, or safety settings. Prepare the controller on the pendant first.

## Dependencies and transports

- `sdk`: official `pyaubo_sdk` 0.26 over ARCS RPC port `30004` (distributed by AUBO Robotics; install the wheel matching your Python/architecture outside this repository). Credentials are read from the `0600` JSON file named by `AUBO_RPC_CREDENTIALS`; writes also require `AUBO_ENABLE_MOTION=1`.
- `sim`: in-process simulator using each model family's built-in modified-DH kinematics, per-joint limits, and digital outputs for offline rehearsal. It models no dynamics, collisions, or gripper physics.

See `config.spec` for every field.

## Build and tests

Build lifecycle stubs from a ROS 2 environment with `rbnx` installed:

```bash
bash scripts/build.sh
```

Run unit tests (uses the simulator and a fake SDK; no ROS or arm required):

```bash
PYTHONPATH=. python3 -m unittest discover -s tests -v
```

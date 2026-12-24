# arm7aix_control

Robonix MCP control service for the seven-axis ARM7AIX robot arm. Wraps the `arm7aix_controller` primitive's ROS 2 topic interface and canonical `robonix/primitive/arm/enable` RPC as tools callable from Pilot / `rbnx chat`:

```
rbnx chat ──MCP──> arm7aix_control ──ROS 2 topics / arm/enable RPC──> arm7aix_controller ──U2CAN──> robot arm
```

## Tools

`move_joint` / `move_pose` / `enable_joints` / `disable_joints` / `get_state`; the contracts are defined in `capabilities/` and the implementation is in `arm7aix_control/main.py`. `move_joint` / `move_pose` wait for feedback to converge (or `motion_timeout_sec` to expire) before returning `reached` / `timed_out` / `final_positions`. See [CAPABILITY.md](CAPABILITY.md).

## Build / start

Driven by the deployment entry point (which lists this package under `service:` in `robonix_manifest.yaml`):

```bash
cd /path/to/arm7aix_robonix
./build.sh    # codegen the MCP contracts for this package
./start.sh    # boot the whole stack (including this service)
```

Standalone debugging:

```bash
rbnx start -p services/arm7aix_control --endpoint 127.0.0.1:50051
```

## Configuration

`rbnx` reads `config.spec` as a `specVersion: 1` YAML schema. Every property is optional; the defaults below match the values used by this deployment. The deployment manifest passes them under the `arm7aix_control` service:

```yaml
service:
  - name: arm7aix_control
    path: ./services/arm7aix_control
    config:
      dry_run: false
      joint_names: [joint1, joint2, joint3, joint4, joint5, joint6, joint7]
      feedback_stale_sec: 1.0
      motion_timeout_sec: 30.0
      joint_tolerance_rad: 0.02
      pose_position_tolerance_m: 0.005
      pose_angle_tolerance_rad: 0.03
      topics:
        joint_states: /arm7aix/joint_states
        end_pose: /arm7aix/end_pose
        joint_command: /arm7aix/joint_command
        pos_command: /arm7aix/pos_command
```

| Field                       | Default                                                      | Meaning                                                                                                                                             |
| --------------------------- | ------------------------------------------------------------ | --------------------------------------------------------------------------------------------------------------------------------------------------- |
| `dry_run`                   | `false`                                                      | `true` makes tools log the intended action without publishing commands or calling the enable RPC. Use it for integration checks without hardware.   |
| `joint_names`               | `joint1` ... `joint7`                                        | Ordered names of the seven joints; must match `kinematics.joint_names` in the primitive's `config/arm7aix.yaml`.                                    |
| `feedback_stale_sec`        | `1.0`                                                        | Age in seconds after which feedback makes `get_state.valid` false and stops motion waits. Must be greater than 0.                                   |
| `motion_timeout_sec`        | `30.0`                                                       | Maximum wait for convergence after `move_joint` / `move_pose` publishes. Must be at least 0; `0` returns immediately without waiting.               |
| `joint_tolerance_rad`       | `0.02`                                                       | Per-joint position tolerance in radians for reporting convergence. Must be greater than 0.                                                          |
| `pose_position_tolerance_m` | `0.005`                                                      | End-effector position tolerance in metres for reporting convergence. Must be greater than 0.                                                        |
| `pose_angle_tolerance_rad`  | `0.03`                                                       | End-effector orientation tolerance in radians for reporting convergence. Must be greater than 0.                                                    |
| `topics`                    | `/arm7aix/{joint_states,end_pose,joint_command,pos_command}` | ROS 2 topic names for the primitive interface. Each must be an absolute topic and match the corresponding `config.*_topic` on `arm7aix_controller`. |

The tolerances and timeout only define how long these MCP tools wait and what they report. Limits, trajectory planning, and fault protection are not part of this service. The primitive enforces them using `config/arm7aix.yaml`; `motion_timeout_sec` does not change the primitive's own timeout. A target rejected by the primitive is logged in `rbnx-boot/logs/arm7aix_controller.log` and returned in `final_positions`.

## Safety

- The tools only publish messages, call the canonical enable RPC, and cache feedback; limit checking, planning, and fault protection all live in the primitive. Do not drive the motors directly, bypassing the primitive.
- `move_joint` / `move_pose` start moving the arm immediately; make sure the workspace is clear of people and obstacles before calling them.
- `disable_joints` removes holding torque and the arm may fall; it is not a hardware emergency stop.
- On site, set `dry_run: true` first to test the tool path end to end, then switch it to `false` once confirmed.

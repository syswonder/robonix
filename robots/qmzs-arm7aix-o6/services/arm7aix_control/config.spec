# arm7aix_control deployment configuration (config.spec)

The `config:` of this instance in `robonix_manifest.yaml` is passed verbatim to
`on_init(cfg)`. All fields are optional; the defaults align with this
deployment's arm7aix_controller configuration.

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
        joint_enable: /arm7aix/joint_enable
        joint_disable: /arm7aix/joint_disable
```

| Field | Type | Default | Description |
|---|---|---|---|
| `dry_run` | bool | `false` | When true, MCP tools only log and do not publish ROS 2 messages (for integration testing without hardware) |
| `joint_names` | 7 strings | `joint1..joint7` | Joint order; must match `kinematics.joint_names` in `config/arm7aix.yaml` |
| `feedback_stale_sec` | float (s) | `1.0` | When no feedback has arrived for longer than this, `get_state.valid=false` and motion tools stop waiting |
| `motion_timeout_sec` | float (s) | `30.0` | Maximum time `move_joint` / `move_pose` wait for convergence; `0` = return immediately after publishing without waiting |
| `joint_tolerance_rad` | float (rad) | `0.02` | All seven joints are considered to have reached the target when their error is below this value |
| `pose_position_tolerance_m` | float (m) | `0.005` | The end-effector is considered to have reached the target when its position error is below this value |
| `pose_angle_tolerance_rad` | float (rad) | `0.03` | The end-effector is considered to have reached the target when the angle between its orientation quaternion and the target's is below this value |
| `topics.*` | string | See above | Must be absolute ROS 2 topic names; must match `config.*_topic` of arm7aix_controller |

Joint limits, velocity/acceleration/jerk limits, trajectory planning, the motor
protocol, and fault diagnostics are not part of this service; the
arm7aix_controller primitive enforces them according to `config/arm7aix.yaml`.
`motion_timeout_sec` is only an upper bound on "waiting for feedback to
converge", not the primitive's motion timeout; targets rejected by the primitive
are written to `rbnx-boot/logs/arm7aix_controller.log`, and the final positions
appear in the `final_positions` field returned by the tools.

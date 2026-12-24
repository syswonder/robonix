# ARM7AIX robot arm MCP control service

`arm7aix_control` wraps the seven-axis ARM7AIX robot arm's ROS 2 feedback/command topics and canonical `robonix/primitive/arm/enable` RPC as MCP tools that Pilot / `rbnx chat` can call directly. It does not access the hardware directly: motion commands and feedback use ROS 2 topics, while `enable_joints` / `disable_joints` call the canonical enable RPC on the `arm7aix_controller` primitive, which handles planning, limit checks, and the motor protocol.

## Tools

| Tool             | Input                         | Output                                                                                          | Description                                                                                                    |
| ---------------- | ----------------------------- | ----------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------- |
| `move_joint`     | `positions: float64[7]` (rad) | `accepted`, `reached`, `timed_out`, `elapsed_sec`, `final_positions[7]`, `detail`               | Seven-axis position target (POS_VEL). Waits for convergence or timeout (`motion_timeout_sec`) after publishing |
| `move_pose`      | `x,y,z` (m) + `qx,qy,qz,qw`   | Same as above                                                                                   | End-effector pose target in `base_link` (MoveP); also waits for convergence or timeout                         |
| `enable_joints`  | None                          | `accepted`, `detail`                                                                            | Enables all seven joints at their current measured positions without creating a motion target                  |
| `disable_joints` | None                          | `accepted`, `detail`                                                                            | Stops motion and disables all seven joints; **holding torque is removed and the arm may fall**                 |
| `get_state`      | None                          | positions/velocities/efforts (7 each), end-effector pose, `valid`, `feedback_age_sec`, `detail` | Reads cached joint and end-effector feedback; use it to check motion progress                                  |

## Behavior and limits

- After publishing a target, `move_joint` / `move_pose` wait up to `motion_timeout_sec` for feedback to enter tolerance: `reached=true` means the target was reached; `timed_out=true` means the timeout expired before convergence (the target may have been rejected by the primitive; see the primitive log). `final_positions` holds the last measured angles/pose. `motion_timeout_sec: 0` falls back to "return immediately after publishing".
- The arm7aix_controller validates and plans targets: targets that exceed limits, are unreachable, or cannot satisfy the velocity/acceleration/jerk limits are rejected and written to `rbnx-boot/logs/arm7aix_controller.log`. `move_pose` constrains only the final TCP pose; the intermediate TCP path is determined by the joint-space trajectory.
- The primitive automatically enables all seven joints on the first valid motion command; you can also call `enable_joints` explicitly beforehand.
- `disable_joints` is not a hardware emergency stop; it removes motor holding torque, so confirm mechanical support before calling it.
- With `dry_run: true`, tools only log and do not publish messages or call the enable RPC, which is convenient for integration testing without hardware.
- `get_state.valid=false` when feedback has not been updated for longer than `feedback_stale_sec`.

# Arm manipulation

Plan, check and execute named, joint and Cartesian arm motion. The native backend reports endpoint checks. The model backend samples the path and submits timed joint trajectories.

Bind arm_provider_id to a standard arm primitive exposing info, get_state and stop, and enable when needed. Native motion also needs move_pose, move_joints and solve_ik with status and cancel. Model motion uses execute_trajectory with status and cancel. Supply deployment-owned workcell_path and a complete URDF/MJCF model before enabling collision_model_complete. Named targets require joints_rad. Only SUCCEEDED with outcome=CONFIRMED confirms measured completion. Inspect and ensure_ready do not move the arm. Unknown outcomes require state inspection and a confirmed stop before another command.

Requests use typed IDL fields. The ok field acknowledges a call and does not prove physical completion.

| Method           | Request and response                                                 |
| ---------------- | -------------------------------------------------------------------- |
| `inspect`        | [Inspect.srv](capabilities/lib/arm_motion/srv/Inspect.srv)           |
| `ensure_ready`   | [EnsureReady.srv](capabilities/lib/arm_motion/srv/EnsureReady.srv)   |
| `plan_motion`    | [PlanMotion.srv](capabilities/lib/arm_motion/srv/PlanMotion.srv)     |
| `move_to_pose`   | [MoveToPose.srv](capabilities/lib/arm_motion/srv/MoveToPose.srv)     |
| `move_to_named`  | [MoveToNamed.srv](capabilities/lib/arm_motion/srv/MoveToNamed.srv)   |
| `move_to_joints` | [MoveToJoints.srv](capabilities/lib/arm_motion/srv/MoveToJoints.srv) |
| `status`         | [Status.srv](capabilities/lib/arm_motion/srv/Status.srv)             |
| `cancel`         | [Cancel.srv](capabilities/lib/arm_motion/srv/Cancel.srv)             |
| `stop`           | [Stop.srv](capabilities/lib/arm_motion/srv/Stop.srv)                 |

Do not replay motion after a timeout or an uncertain outcome. Resolve operation status and confirm stopping first.

# service-piper-moveit-rbnx

![Piper setup (RK3588 example)](assets/robot.jpg)

Photo source: [robot-agilex-piper-rk3588](https://github.com/syswonder/robot-agilex-piper-rk3588), assets/promo/01.jpg (commit eb3db9c).

Robonix package for **arm motion planning + execution** on the Piper + Orbbec Dabai DCW grasp pipeline. Wraps the upstream MoveIt config (`piper_with_gripper_moveit`) plus the C++ `moveit_control_node_yolo` grasp executor. Owns the `service/manipulation/*` namespace.

Catalog name: `robonix.service.piper_moveit`.

## Capability surface

| Contract                                       | Mode | Transport | Source / handler                                      |
| ---------------------------------------------- | ---- | --------- | ----------------------------------------------------- |
| `robonix/service/manipulation/driver`          | rpc  | gRPC      | `Driver(CMD_INIT, config_json)` — lifecycle gate      |
| `robonix/service/manipulation/execute_grasp`   | rpc  | gRPC/MCP  | `ExecuteGrasp(pose, gripper_width, timeout) → result` |
| `robonix/service/manipulation/reset`           | rpc  | gRPC      | `Reset() → move arm to safe home pose`                |

Extra contract TOMLs shipped under `capabilities/service/manipulation/` (`demo`, `demo_place`) are handler helpers used during bring-up; they are not exposed in the deploy manifest.

## Design intent (most-conservative path)

The C++ `moveit_control_node_yolo` is battle-tested upstream. The MoveIt `MoveGroupInterface` Python API is less stable than its C++ counterpart. Re-implementing the planning + execution logic in Python carries real risk for zero gain. The C++ controller from the existing Syswonder integration is retained with its ROS topic and status-poll interface:

| component                    | provenance                                | what we do                                        |
| ---------------------------- | ----------------------------------------- | ------------------------------------------------- |
| MoveIt config (URDF/SRDF/…) | upstream `piper_with_gripper_moveit`      | fetch pinned source, apply the adaptation patch, colcon-build                     |
| `moveit_control_node_yolo`   | upstream `piper_moveit_control`           | existing integration, colcon-build                     |
| Top-level launch             | upstream `piper_moveit.launch.py`         | **fork** (see below)                              |
| atlas Service wrapper        | new (`piper_moveit/main.py`)              | only Python we own                                |

### Signalling flow

```
                 Pilot LLM (or skill-pick-rbnx)
                          │
                          ▼
          MCP   manipulation/execute_grasp  (PoseStamped + width)
                          │
                          ▼
              ┌─ publishes /graspnet/grasps  (graspnet_msgs/GraspPose)
              │
              ▼
       C++ moveit_control_node_yolo  (integration)
              │
              ├─ tf2 transform → arm/base_link
              ├─ MoveGroupInterface plan
              └─ execute via FollowJointTrajectory action
                          │
                          ▼
              primitive-agilex-piper-arm-rbnx executes on real hardware
                          │
                          ▼
              piper_ctl publishes /arm/arm_status (PiperStatusMsg)
                          │
                          ▼
   ◄─── execute_grasp polls busy → idle, returns success/elapsed
```

## Launch fork (`launch/piper_moveit_rbnx.launch.py`)

The launch starts the legacy mock ros2_control action controllers, headless MoveIt, the prefixed model and the C++ grasp adapter. Its original controller feedback and command echo are wired to /arm/joint_states. The shared Piper driver now receives commands on /arm/joint_command and exposes measured feedback on /arm/joint_states_single. MoveIt therefore needs a confirmed control bridge and joint-name mapping before it can be activated with the migrated driver. The legacy command echo is not a measurement of the physical arm.

The default body continues to use roboarm_ik. This package is a reversible migration candidate for later validation of a real controller, measured feedback, TF and stop behavior.

## Frame tree (post-boot)

Two parallel subtrees, joined at `link6 ↔ arm/link6`:

```
unprefixed (piper_description + easy_handeye2):    prefixed (this package):
    base_link                                          arm/world  ──┐
       └── link1 ── ... ── link6                       arm/base_link │ static
                              ├── camera_*             arm/link1     │ joints
                              │                        ...           │ from URDF
                              └── arm/link6 ◄═════════ arm/link6 ────┘
                                  (identity static TF — the bridge)
```

Both subtrees describe the **same physical robot**, just under different frame-name conventions. The bridge means `tf_buffer_->transform(camera_color_optical_frame_pose, arm/base_link)` walks: `camera_* → link6 → arm/link6 → arm/base_link`, and works.

## Boot ordering

- Requires `primitive-agilex-piper-arm-rbnx` (publishes `/arm/arm_status`; the sentinel waits for the first sample);
- Requires `primitive-agilex-piper-handeye-rbnx` (static `link6 → camera_color_optical_frame` TF used inside `execute_grasp`);
- Requires `primitive-agilex-piper-description-rbnx` (provides the unprefixed TF subtree);
- Independent of `service-object-detect-rbnx` / `service-grasp-pose-rbnx` at boot time (no perception dep during Init).

## Driver-init lifecycle

```
on_init ── parse cfg
       ── log atlas deps (informational)
       ── spawn rclpy bridge thread
            (publisher /graspnet/grasps,
             subscriber /arm/arm_status)
       ── spawn `ros2 launch piper_moveit_rbnx.launch.py`
            (RSP + move_group + cpp executor)
       ── sentinel-wait for first /arm/arm_status sample
            (proves piper_ctl_rbnx is alive)

on_deactivate ── kill launch group + stop rclpy thread
```

`on_init` is heavy — sentinel timeout default 60 s because launch takes ~5–10 s to bring up `move_group`, and we need real piper joint feedback to flow before we declare ourselves ACTIVE.

## `execute_grasp` semantics — two-phase wait

1. **busy phase** (≤ ⅓ × `timeout_s`): wait for `/arm/arm_status` to transition to non-zero (i.e. arm started moving). If never: either the C++ node did not pick up our publish, or the goal was already physically satisfied → fail conservatively.
2. **idle phase** (remaining budget): wait for return to 0 (idle).

`success=True` iff both phases complete in budget.

## Layout

```
service-piper-moveit-rbnx/
├── package_manifest.yaml
├── capabilities/
│   ├── service/manipulation/{driver,execute_grasp,reset,demo,demo_place}.v1.toml
│   └── lib/manipulation/srv/ExecuteGrasp.srv
├── launch/
│   └── piper_moveit_rbnx.launch.py   # fork of upstream launch
├── piper_moveit/
│   ├── __init__.py
│   └── main.py                       # robonix Service + rclpy bridge
├── scripts/
│   ├── build.sh                      # colcon + rbnx codegen --mcp
│   └── start.sh
└── src/                              # integration ROS packages
    ├── piper_moveit/                 # piper_with_gripper_moveit + piper_no_gripper_moveit
    ├── piper_moveit_control/         # C++ moveit_control_node_yolo
    ├── piper_humble/                 # empty shell (referenced by cmakelists)
    ├── piper_msgs/                   # PiperStatusMsg etc.
    └── graspnet_msgs/                # GraspPose etc. (full version)
```

## Config (passed via `Driver(CMD_INIT, config_json)`)

```yaml
arm_group_name:       arm                              # MoveIt SRDF group
end_effector_link:    arm/link6                        # in prefixed tree
gripper_action_name:  /gripper_controller/follow_joint_trajectory
sentinel_timeout_s:   60.0                             # wait for /arm/arm_status
```

All four are optional (defaults match upstream). `end_effector_link` intentionally uses the prefixed `arm/link6` — MoveIt's planning frame is `arm/world`, so the EE link lives in the prefixed subtree.

## Build / run standalone

```bash
bash scripts/build.sh                                 # colcon (~30–60 s)
ROBONIX_ATLAS=127.0.0.1:50051 \
    bash scripts/start.sh
```

## Verification

```bash
# 1. atlas-side
rbnx caps | grep manipulation
# expect: piper_moveit ACTIVE, contracts:
#   robonix/service/manipulation/{driver, execute_grasp, reset}

# 2. ROS-side (the cpp bridge is up)
ros2 topic info /graspnet/grasps                 # expect 1+ subscribers (cpp node)
ros2 node list | grep moveit_control             # the cpp node

# 3. TF bridge
ros2 run tf2_ros tf2_echo arm/base_link camera_color_optical_frame
# Expect a transform composed of:
#   arm/base_link ← arm/joint{1..6} ← arm/link6  (RSP, prefixed)
#   arm/link6 ←IDENTITY← link6                   (the bridge)
#   link6 ← <calib> ← camera_color_optical_frame (easy_handeye2)

# Validate controller and feedback wiring without sending motion first.
```

## Failure modes

| symptom                                                                       | cause                                                                                    | fix                                                                                             |
| ----------------------------------------------------------------------------- | ---------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------- |
| `sentinel: no /arm/arm_status sample within 60s`                              | piper_ctl_rbnx not ACTIVE, or `auto_can_setup` failed                                    | `rbnx caps \| grep piper_ctl` to confirm; bring up CAN manually if needed                       |
| `execute_grasp: timeout: arm_status never went busy`                          | C++ node did not subscribe `/graspnet/grasps`; or move_group rejected the goal silently  | check `ros2 topic info /graspnet/grasps` for subs; check `move_group` logs                       |
| MoveIt plans against wrong joint values                                       | `/arm/joint_states_single` remap not taking effect                                       | check the launch fork — verify `joint_states_topic` in `move_group_configuration`                |
| TF lookup error in cpp `arm/base_link → camera_color_optical_frame`           | Static bridge `link6 ↔ arm/link6` not running, OR easy_handeye2 calib not staged         | check `ros2 run tf2_ros tf2_echo link6 arm/link6` is identity; verify easy_handeye2 is ACTIVE   |
| `FollowJointTrajectory action server not advertised`                          | piper_ctl_rbnx does not expose this action                                               | bridge work in piper_ctl_rbnx — out of scope for this package                                    |

## License

This package declares MulanPSL-2.0. The fetched piper_ros configuration retains its upstream MIT license. The existing piper_moveit_control package declares BSD in package.xml; confirm the source and redistribution rights before publication.

## Dependencies and build

The ROS packages from agilexrobotics/piper_ros are fetched at commit 017ffefa64511bc6325bd77ddc4e16065c152051 by the shared Piper driver build helper, and the MoveIt-specific adaptation patch is applied in rbnx-build. The Piper model is installed from ../../urdf into the MoveIt overlay. The existing custom piper_moveit_control package is retained. The shared graspnet_msgs superset is built from the Piper driver directory. ROS Humble, colcon, MoveIt and the Robonix CLI are needed; see scripts/build.sh for the system packages. Build from this package directory with bash scripts/build.sh. The default body uses roboarm_ik; activate MoveIt only in an explicit validation deployment after confirming its controller and TF integration.

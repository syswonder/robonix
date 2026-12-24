# piper_linker -- Piper + LinkerHand O6 (right) MuJoCo simulation body

Workbench pick-and-place scene: 3 task objects and 3 place-zone markers on the tabletop, with two cameras observing the workspace.

## What it can do

| Capability                                | Input            | Description                                                                                                                                    |
| ----------------------------------------- | ---------------- | ---------------------------------------------------------------------------------------------------------------------------------------------- |
| `robonix/skill/manipulation/list_skills`  | -                | Skill list (names + call examples). Answers "What skills do you have?"                                                                         |
| `robonix/skill/manipulation/scene_query`  | query (optional) | **What is on the table**: object name/colour/shape/world coordinates, whether each is in the hand, place zones                                 |
| `robonix/skill/manipulation/pick_object`  | target           | **Pick it up**. Async: returns `run_id` immediately, the executor polls `/status` automatically                                                |
| `robonix/skill/manipulation/place_object` | location         | **Put it at the specified place**. Async, same as above                                                                                        |
| `robonix/skill/manipulation/hand_gesture` | gesture          | Dexterous hand gestures: `open` / `fist` / `point` (index) / `peace` / `ok` / `thumb` (thumbs up)                                              |
| `robonix/skill/manipulation/arm_pose`     | pose             | Arm poses: `home` / `forward` / `side` / `low`                                                                                                 |
| `robonix/skill/manipulation/set_joint`    | joint, value     | Single-joint target (radians). Arm `joint1..joint6`; hand `rh_thumb_cmc_yaw` / `rh_thumb_cmc_pitch` / `rh_{index,middle,ring,pinky}_mcp_pitch` |
| `robonix/skill/manipulation/sim_state`    | -                | State summary + raw JSON                                                                                                                       |
| `robonix/skill/manipulation/sim_reset`    | -                | Reset to keyframe home (objects also return to their initial poses)                                                                            |

`pick_object` / `place_object` each register `<id>/status` and `<id>/cancel`, which is how the Executor classifies them as **asynchronous capabilities**: a call returns immediately, work runs in the background, and the status is polled every 2 s until `SUCCEEDED`/`FAILED`. Callers should not poll themselves and should not issue duplicate calls.

## Objects and place zones in the scene

| Object id            | Display name  | Shape                  |
| -------------------- | ------------- | ---------------------- |
| `task_red_cube`      | red cube      | 5 x 5 x 9 cm cuboid    |
| `task_green_box`     | green box     | 5 x 5 x 9 cm cuboid    |
| `task_blue_cylinder` | blue cylinder | dia. 5 x 9 cm cylinder |

`target` accepts English names and colour words (e.g. `red cube` / `red` / `blue` / `blue cylinder`). Chinese aliases remain accepted for compatibility, and the object and zone display labels carried in the simulation's own data are still Chinese strings; the skill's surrounding text is English, and the English names are the recommended interface.

Place zones: `left` / `center` / `right`, corresponding to the three coloured markers on the tabletop.

## Input/output units and frames

- All angles are in **radians**, consistent with the MJCF joint ranges;
- the 6 hand drive channels take joint angles directly (0 = open, upper limits as per each joint's range);
- positions are in the world frame (origin at the arm base), in metres; the end-effector pose is the origin of `rh_hand_base_link`.

## How it is implemented

The skill only translates MCP \<-> HTTP and calls the HTTP API of `piper_linker_sim`:

```
GET  /objects                 table object list + place zones
GET  /camera/{name}/frame.jpg camera snapshot (JPEG)
GET  /camera/{name}/info      intrinsics K / extrinsics (position, rotation)
POST /manipulation/pick       {target}       -> {accepted, run_id, message}
POST /manipulation/place      {location}     -> {accepted, run_id, message}
GET  /manipulation/status     ?run_id=<id>   -> {known, state, detail}
POST /manipulation/cancel
GET/POST /state /control /sim
```

This corresponds to the "Native MuJoCo + thin adapter" route in the guide, treating the HTTP API as the Bridge boundary. Kinematics, grasp poses and failure verdicts are all inside the simulation process (`piper_linker_sim/manipulation.py`), matching the division of labour in a real-robot deployment where "the skill calls the SDK/driver (arm over CAN, right-hand O6 over Modbus) and the driver handles motion".

## How grasping works (important)

- **Motion**: the 6-joint arm IK uses damped least squares + line search + random restarts; the expensive solve runs asynchronously in a background thread and does not block physics stepping. After solving the target joint vector it no longer slews at constant speed waypoint by waypoint or brakes at every point; instead it uses C2 joint trajectories with zero start/end velocity and acceleration and quintic time scaling: a quintic polynomial for a single segment, a clamped cubic spline for multiple waypoints, budgeting the shortest duration from `ARM_VEL*`/`ARM_ACCEL*` (configured separately for empty/loaded). `MoveArm`, `GoHome` and `_cartesian_move` all use the same `ArmTrajectory`; at the end it still waits for the physical joint positions and velocities (default `tol=0.035 rad`, `vtol=0.03 rad/s`) to converge before moving to the next keypoint. Picking fuses "approach high -> low" into a continuous arc, placing fuses "transfer high -> lower low" into a continuous arc; the low-position palm alignment, hand closing, tactile check, transport re-check and placement acceptance are all retained. The wrist at the home pose is a singular configuration (j4/j6 axes collinear), so no Jacobian servo is used. The wrist position actuators (kp=10/40) have 0.03-0.07 rad steady-state error under load; before grasping a **Cartesian closed-loop alignment** is done (measure the actual palm pose, add the error to the command and go again, converging to 1-8 mm) -- without it the fingertip would either hang 15 mm outside the object (looking like telekinetic suction) or insert 10 mm into it.
- **Grasp pose and sequence**: corresponds step by step to the `direct_down` mode of the real-robot reference flat-grasp implementation (`catch_with_linker_hand_flat.py`, source-only, not migrated): set the wrist to the flat-grasp orientation in place (`pin_wrist_in_place`) -> open the hand -> go directly above the grasp point -> descend vertically to grasp height -> palm closed-loop alignment -> make a fist (`close_fist`) -> tactile check (`check_grasped`) -> lift vertically in the original pose -> check whether the object follows the hand. The palm stays flat throughout and the wrist never flips.
- **Gripping is finger friction clamping**: the finger joint position servos (kp=20, torque limit 0.1 Nm ~ 2.5 N fingertip force) close and are blocked by the object, stopping part-way and pressing out normal force, lifting the object by friction. Physics solving stays on throughout and object collision participates throughout, with **no suction or constraint fallback whatsoever** -- so combinations that cannot be grasped (hand not at the grasp point, too few contacts, insufficient clamping force, object not following the hand after lifting) are genuine failures, just like on the real robot.
- **What can be grasped is decided by the hand; the objects were designed for this hand**: palm length 113 mm, four-finger span 64 mm, phalanges can only reach about 24 mm below the palm surface. The objects are made **5 cm cross-section / 9 cm tall**: a 3 cm square column tips over too easily (a clamping force above 0.15 N = weight x half-width / grasp height pushes it over; measured already tilted 18 deg when picked and it inevitably falls when put down; 4 cm also falls; 5 cm only tilts 6 deg and stands), and anything thinner cannot be pinched by the fingers either. **Spacing 18 cm** (the open thumb in flat grasp sweeps about 12 cm toward the palm side, and denser spacing knocks over neighbouring objects). The grasp geometry constants (`A_FINGER=0.105`, `B_PALM=0.060`, `GRASP_UP=0.015`, fist-closing amounts) were scanned with `piper_linker_sim/tools/fit_grasp.py` under the criterion "when closing freely the fingertip would penetrate the object surface by 2-3 mm"; they are not calibrated values.
- **Home pose matches the real robot**: all six joints at 0 deg (the real-robot reference `piper_ctrl_by_sdk.py` has `move_to_home()` = `set_arm_angles([0,0,0,0,0,0])`, in degrees), and the simulation keyframe `home` is all zeros. Earlier the simulation used [0, 90 deg, -77.3 deg, 0, 0, 0], which did not match the real robot.
- **The simulation needs no hand-eye calibration**: the real robot has to back-project YOLO pixels to tabletop coordinates and therefore has a `flat_handeye` calibration matrix; in simulation object poses are MuJoCo ground truth, so this step is absent.

## Runtime prerequisites

- The simulation service is running (`sim_url`, default `http://127.0.0.1:8010`). The deployment's `start.sh` starts it automatically; manual start: `cd piper_linker_sim && MUJOCO_GL=egl uv run server.py`
- `on_activate` performs a health check against the simulation service and returns `Err` on failure (it does not pretend to be ACTIVE).

## When to use / when not applicable

- Suitable for: demos, pick/place task orchestration, validation of simulation \<-> real-robot interface semantics;
- Not supported: mobile navigation (no mobile base), objects outside the tabletop, arbitrary placement coordinates (only the three marked zones).

## Differences from a real-robot package

Physical hardware is outside the scope of this simulation deployment, and no hardware deployment instructions are provided here. The simulation keeps joint names/units/gestures/coordinate conventions consistent with the physical system's real-robot drivers (LinkerHand SDK for the right-hand O6 over Modbus, Piper CAN driver) so that future simulation \<-> real-robot switching stays straightforward. The differences are limited to the perception source (simulation ground truth vs cameras + scene service) and the actuator parameters (the finger joint kp/torque limits in simulation are simulation-specific values, not official hardware parameters). The legacy real-robot scripts referenced above (`catch_with_linker_hand_flat.py`, `piper_ctrl_by_sdk.py`) are source-only references and were not migrated into this deployment.

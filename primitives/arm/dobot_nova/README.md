# Dobot Nova arm

This primitive targets Dobot Nova arms with the V4 TCP/IP API. It runs independently of the gripper and camera. The [hardware tests](../../../robots/dobot-nova5/README.md#hardware-results) covered the Nova5. For another Nova model, verify the controller type, joint limits, measured flange-to-TCP transform and workspace for that installation.

## Build and test

Prepare the [build inputs](../../_shared/README.md) and run these commands from the Robonix root. The arm needs no mesh archive.

```sh
rbnx validate primitives/arm/dobot_nova
rbnx build -p primitives/arm/dobot_nova
cd primitives/arm/dobot_nova
rbnx-build/venv/bin/python -B -m pytest -p no:cacheprovider -q tests
```

The build uses the workspace lockfile for the API and installs the `robot` extra from [nova5-support v0.2.0](https://github.com/mikequ95/nova5-support/releases/tag/v0.2.0) with NumPy, SciPy and the pinned V4 SDK. Rebuild after changing a contract.

The arm uses pose transforms and stability checks without loading OpenCV. It requires no camera SDK, serial library or report generator.

The tests check that the arm imports its support package without loading camera or serial modules. The Linux tests replace the SDK before any connection. They exercise the adapter and shared Driver. A separate client process calls all four generated gRPC interfaces over a local Unix socket. The tests simulate motion and faults. Physical commissioning remains a separate step.

## Installation settings

See [config.spec](config.spec). Supply an absolute `calibration_config` path to a private installation JSON file and an absolute `operation_dir` on persistent local storage. The deployment can use the instance name `nova5_arm`. Keep machine settings outside the repository. The JSON must be a regular file owned by the runtime user or root, without group or other write permissions.

- `robot` specifies the controller host and the Dashboard and feedback ports. The defaults are 29999 and 30004. Any explicit settings must agree across both files. Leave `sdk_path` unset.
- `tcp.flange_to_tcp_mm_deg` gives XYZ in millimetres followed by fixed XYZ angles in degrees. The example installation uses a 174 mm offset along flange Z with no tool rotation. Supply the measured transform for the installed tool.
- `motion.workspace_min_mm` and `motion.workspace_max_mm` bound flange endpoints in base XYZ. The TCP uses the same bounds unless both `motion.tcp_workspace_min_mm` and `motion.tcp_workspace_max_mm` specify a separate box in millimetres. Both boxes apply at the start and target. Check `joint_lower_rad` and `joint_upper_rad` for all six axes.
- Verify the installed tool mass and centre of gravity on the controller. The primitive leaves the controller's payload settings unchanged.
- The primitive setting `motion_enabled` defaults to `false`. Motion also requires `motion.enabled` and `tcp.measured_and_verified` in the installation JSON. The primitive never enables the robot, clears alarms or changes frames.
- Set `expected_robot_type` to the controller feedback type for the installed model. The Nova5 default is 161 (signed byte −95). Missing or mismatched types invalidate feedback until reconnect. Verify firmware support during commissioning. A matching type alone cannot establish firmware compatibility.
- Set `motion.speed_mm_s` in the installation JSON to a whole number from 1 to 50 for motion. The optional primitive setting `speed_mm_s` must match it.
- Set `move_timeout_s` to override the installation’s `motion.timeout_s`. The driver accepts 2 to 300 seconds and defaults to 100 when both settings are absent.

`speed_mm_s` controls the requested Tool0 flange speed for `MovL`. Rotation can change the speed at the tool tip. The Nova5 deployment uses 50 mm/s and a 200-second driver timeout.

## Independent use

See the [single-primitive deployment](../../_shared/README.md#standalone-deployment), [offline Atlas and Soma test](../../_shared/README.md#atlas-and-soma-offline-test) and [interface list](CAPABILITY.md). A feedback-only installation needs `robot.host` and the installed tool transform. The following JSON illustrates the shape for a tool measured at 174 mm. Replace the reserved hostname and the transform with the installation values.

```json
{
  "robot": {"host": "controller.invalid"},
  "tcp": {"flange_to_tcp_mm_deg": [0, 0, 174, 0, 0, 0]}
}
```

Activation requires fresh feedback from the configured model in User0 and Tool0. An active arm can report state while the controller is busy. Before a move, the arm checks idle state, actual joint speeds and Dashboard mode. It uses the latest feedback pose for the workspace and travel time checks. A nonzero `RunQueuedCmd` or `ProgramState` alone does not indicate motion.

An independent deployment needs only this package, its declared dependencies and the shared guard. With motion disabled it opens only the feedback port. State reads still need a valid TCP transform and fresh feedback in the configured frames. They require no motion section, Dashboard pose check or motion timeout. Closing this feedback connection does not run a stop check or clear existing fault markers. Motion-enabled sessions keep the Dashboard and stop checks. For an independently supervised installation without a task owner, `require_task_owner=false` allows a standard gRPC `Channel.call` on `robonix/primitive/arm/pos_command`. Pass an iterable of exactly one Pose. The closed stream is bound to the activation in which the server received it. An existing owner still blocks ordinary writes. This setting does not authorize motion, verify caller identity or bind separate calls to a previous observation. Keep task ownership enabled for the Nova5 skill.

## Command checks

An owned command must include one `x-robonix-arm-session` from the latest arm status and one `x-robonix-config-sha256` with the lowercase SHA-256 of the exact installation JSON bytes, in addition to the task ID. An owned command in a shared installation also requires `x-robonix-gripper-session`. The arm checks the gripper lock, session and configuration on entry and again after querying the controller queue. Activation takes the operation lock while clearing the old session. Reinitialize after any installation file change. Rebuild the packages used in that deployment when the shared guard changes.

The arm accepts feedback up to 1.5 seconds old by default. Before submission it waits up to 3 seconds for all measured joint speeds to fall below 0.5 deg/s in absolute value. Normal motion uses no pose window, target speed test or Tool0 speed threshold.

Starting 0.25 seconds after dispatch, the arm requires three consecutive checks of the command ID, idle state, joint speeds and measured pose. Each check queries Dashboard again and matches the V4 feedback command ID to the accepted move. The checks can share a fresh feedback packet. If the matching command is idle but off target more than two seconds after dispatch, the arm requests a stop. This deadline does not apply while the arm is moving. The Dashboard flange pose must be within 1 mm and 1 degree of the target. Set `robot.position_tolerance_mm` and `robot.orientation_tolerance_deg` to tighten these tolerances.

After an uncertain move or during shutdown, the arm waits up to five seconds for fresh feedback. It accepts disabled or enabled idle mode (4 or 5), consistent enable status and measured speeds below 0.5 degrees per second on all six joints. A running or paused controller, a fault or a collision cannot confirm a stop. Drag and jog modes are outside the idle modes. A confirmed stop alone cannot establish that the queue is empty.

The driver reads the model code and joint limit defaults from [config.spec](config.spec). A deployment can override them for a verified controller. The `stationary` feedback flag uses only `joint_speed_limit_deg_s`, `linear_speed_limit_mm_s` and `angular_speed_limit_raw` from `robot.stationarity`. A legacy manifest can still pin those values. The calibration tool reads the sampling window and pose tolerances from the installation file. These settings do not change normal motion or stop confirmation.

## Exclusive access and recovery

All cooperating processes for one installation must share the same private directory (mode 0700, same user). The arm holds `arm.lock` while connected. Each writer must take a nonblocking exclusive flock on `operation.lock` and respect the live device locks. Task ownership changes must take that lock too. Keep the directory and lock files in place.

By default a command needs exactly one `x-robonix-task-id` gRPC metadata value matching the private `owner` file. Use a unique task ID of 1 to 128 ASCII letters, digits, dots, underscores or hyphens with an optional final newline in the file. An external task must manage this file. Standalone installations with `require_task_owner=false` still enforce an existing owner. This coordinates trusted local clients. It provides no authentication against another local process.

The arm holds `pending` through command verification. A preflight failure or explicit `MovL` rejection releases it. Each new request repeats the checks against fresh feedback.

After an acknowledged move, a missed target, timeout or feedback error fails the request and triggers one `Stop`. A positive stop reply, fresh joint speeds below the limit and controller idle confirmation release the lock for a new request. The primitive never retries a move. Cancellation during execution, a missing command reply or an unconfirmed stop blocks further motion in the session. A failed stop check holds `arm.unconfirmed` until the device closes.

With task ownership enabled, locks expire when their process exits. A new task checks live arm and gripper feedback. In standalone deployments, inspect unresolved markers. After an interruption, verify the load, full path clearance and controller queue. Keep controller safety functions active and the physical emergency stop accessible.

See [CAPABILITY.md](CAPABILITY.md) for units, stream behavior and feedback history.

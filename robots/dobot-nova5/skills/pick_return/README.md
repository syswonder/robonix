# Nova5 pick, place and home

The Nova5 skill uses the calibrated [wrist camera](../../primitives/wrist_camera/README.md), [Dobot Nova arm](../../../../primitives/arm/dobot_nova/README.md) and [DH PGI gripper](../../../../primitives/gripper/dh_pgi/README.md). The three actions share a durable task journal. Each call runs one worker. See [CAPABILITY.md](CAPABILITY.md) for their order and results.

## Offline build and test

Prepare the [build inputs](../../README.md#build-inputs), including cached dependencies for `nova5-support[calibration]` and the skill’s `test` extra for simulated PGI and JPEG tests. Run these commands from the Robonix root.

```bash
pkg=robots/dobot-nova5/skills/pick_return
rbnx validate "$pkg"
UV_OFFLINE=1 rbnx build -p "$pkg"
cd "$pkg"
rbnx-build/venv/bin/python -B -m pytest -p no:cacheprovider -q tests
```

Each build generates the arm and gripper status clients and the PGI preparation client. Rebuild the gripper and skill together after adding `gripper/dh_pgi/prepare` to the deployment.

The build installs the [local Nova5 wrist library](../../python/nova5_wrist/) for calibration and arm feedback checks. Rebuild the camera and skill together after changing this library. The skill receives native pixels and verifies the arm session and calibration digests over gRPC `camera/snapshot`. Its workers need neither the camera source tree nor the Orbbec SDK.

The interlock tests use the simulated arm and PGI from both primitive test directories to check mutual exclusion, process crashes and fault handling. The integration tests run the skill workers and gRPC handlers over local Unix sockets. The device implementations, image source, Atlas and model responses are simulated. No model credentials or devices are needed.

## Installation settings

The package requires `settings`, an absolute path to a trusted private workflow JSON file. Relative calibration and artifact paths resolve from that file. Use the deployment's measured configuration and the following fields.

| Field                                                          | Meaning                                                                                                                                      |
| -------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------- |
| `calibration_config`                                           | Same JSON as the arm, PGI and camera. Use measured intrinsics, hand-eye transform, plane and TCP.                                            |
| `operation_dir`                                                | Absolute path to the same persistent directory used by the arm and gripper, owned by the runtime user with mode 0700.                        |
| `artifacts_dir`                                                | Private, user-owned persistent directory (mode 0700) for the task journal, images, trace and worker logs. Defaults to `.artifacts`.          |
| `arm_provider_id`, `gripper_provider_id`, `camera_provider_id` | Default to `nova5_arm`, `nova5_gripper` and `nova5_wrist_rgb`.                                                                               |
| `object_description`, `object_height_mm`                       | Describe the target box and enter its measured height (40 to 60 mm). Its rectangular top must have visible corners and edges of 20 to 90 mm. |
| `grasp`                                                        | Optional table-relative TCP heights and travel in millimetres. Omitted fields use the [example settings](../../settings.example.json).       |
| `allowed_xy_mm`                                                | Use `"board"` for the calibrated print or `[[xmin,xmax],[ymin,ymax]]` for the box centre in base coordinates.                                |
| `home_flange_mm_deg`                                           | Six verified User0/Tool0 flange values in millimetres and fixed XYZ degrees.                                                                 |

The local Atlas address defaults to `ROBONIX_ATLAS=127.0.0.1:50051`. All gRPC endpoints must use `127.0.0.1`. Pick and place use `VLM_API_KEY` to send images to `VLM_BASE_URL`. Set `VLM_MODEL` to the same vision model as Pilot. The skill defaults to `gpt-6-astra` when the variable is absent. The endpoint must accept images and structured JSON decisions over the chat completions API. `VLM_REASONING_EFFORT` defaults to `high`. Remote model endpoints require HTTPS. HTTP is accepted only on loopback. Home needs no model.

For `"allowed_xy_mm": "board"`, keep the print in its calibrated position. The skill uses the printed square count and spacing from the board configuration and `T_base_board` from the saved plane. Each view must place all four projected box corners inside the printed grid. Set `board_inset_mm` to the measured inward margin for edge fixtures and localization error. It defaults to zero. Keep the gripper, camera, cables and full path clear even when the box fits.

For a rectangle, measure the allowed box centre positions in the robot base frame. Each view checks the centre against these bounds. The calibration print can be removed. Allow room for the rotated box, open fingers and fixtures when choosing the bounds. Verify the support height and the full path again if the table or base moves.

The skill uses `object_description` in every visual decision. Identify the box by visible features that distinguish it from the fingers and other objects. The wrist images must show enough fixed tabletop detail to verify lift and placement. The skill aborts if the model cannot confirm the result.

At the hover pose, pick compares the measured TCP orientation with the two opposing grasps along the short axis of the box. It chooses the smaller 3D rotation. Later views compare the jaw axis modulo 180 degrees. Verify the wrist camera view and cable clearance for either orientation.

### Grasp heights

Set the following values under `grasp` in the private settings file. All heights refer to the TCP above the calibrated table at the target XY.

| Field                   | Default (mm) | Use                                                          |
| ----------------------- | -----------: | ------------------------------------------------------------ |
| `observation_height_mm` |          200 | Observe, centre and retreat after a rejected pregrasp check. |
| `pregrasp_height_mm`    |           75 | Check the approach and make the first retreat after release. |
| `grasp_height_mm`       |           35 | Close on the box and return it to the same height.           |
| `lift_distance_mm`      |           30 | Lift this far above the grasp height.                        |
| `retreat_margin_mm`     |            2 | Add this margin to the observation height after placement.   |

Keep the grasp height at least 25 mm and below the box top. The pregrasp height must clear the box and stay below the observation height. Observation and home require at least 200 mm of clearance. Allow for settling error when setting the retreat margin. Check the full route against the stage travel limits before using a new setup.

### Action checks

Activation checks the settings and calibration chain. Before each pick, place or home worker starts, the skill checks the installation and compares the settings and calibration to those at activation. Keep independent accuracy measurements in the [site acceptance record](../../README.md). The worker does not require a report file. An explicit XY rectangle must fit inside the TCP bounds. Board mode checks each target against the TCP bounds. Before descent, the skill checks the grasp endpoint and the planned wrist turn and return to home against both boxes. Both the flange and TCP must fit at home. The home TCP and the starting TCP for pick need at least 200 mm of clearance above the calibrated plane. Changing the installation or calibration during a task blocks subsequent commands.

Each action checks motion permission, the measured flange-to-TCP transform, table clearance, arm state and flange and TCP workspace bounds. The arm enforces the configured whole-number flange speed from 1 to 50 mm/s. The primitives enforce their motion permissions, including permission to open the PGI.

Only `pick` requests PGI preparation. Clear the full jaw travel before requesting a pick. If uninitialized, the PGI can move during initialization before the installation's force and speed settings take effect. The gripper applies mismatched settings and verifies both registers before the skill proceeds. A failed preparation ends the pick.

Pick checks the measured box height, camera calibration, grasp area and planned return. Start with an empty PGI at its target opening and the TCP at least 200 mm above the table. Place checks the retained grasp, its original position and image, the current gripper position within five raw units of the recorded grasp and the calibration used for pick.

Home needs an empty, fully open PGI, table plane, starting clearance and a valid home target. It does not read the camera calibration files or require box dimensions, a grasp region or a model key. A separately configured camera provider still has its own activation requirements. Endpoint checks alone cannot establish path clearance.

The skill projects original BGR pixels onto the calibrated plane at the measured box height using the actual flange transform. The wrist camera checks the feedback window once and returns the measured flange transform with the frame. Rebuild the camera and skill together. The skill takes a new clearance image after lateral centering. The skill checks calibration files and task ownership again before commands. The arm confirms arrival. The skill verifies PGI target readback, stable contact and visual evidence of lift and placement.

The skill checks the wrist image age (`motion.max_snapshot_age_s`, default 60 seconds) before dispatching the closing command. The gripper operation retains its 90-second overall timeout and a five-second wait for the provider to finish observing the write. Once contact is stable, the lift uses live arm and gripper feedback. The next snapshot starts a new image deadline for visual verification against the pre-lift frame.

The skill reads the current arm state before PGI preparation, before each position command and after the final gripper check. It confirms contact or full opening with three distinct PGI readings. It never repeats a write to confirm the result.

Before each arm command the skill checks the current pose and gripper state. The [arm](../../../../primitives/arm/dobot_nova/README.md#command-checks) verifies readiness and arrival. The arm sets the motion deadline. The skill allows up to 315 seconds per call, including preflight and stop handling, then reads the gripper and the latest arm pose. A deadline cancels the call and starts stop verification. The skill never automatically resubmits a move.

## Failure handling

The skill checks the measured PGI endpoints against `gripper/info`. The estimated box width must fit between the endpoints. Each `gripper/move` receives one absolute opening in metres, the calibrated minimum for closing or maximum for opening. Reaching the minimum without contact fails the grasp. Pick requires three stable contact readings before lifting. Opening requires three full-open readings. Force and speed come from the installation.

In `run.log`, `hand_command` records the requested target before dispatch. Each fresh `hand_feedback` records the sample time, target and actual positions, grip and initialization states, IO mode, force and speed setpoints and any fault. The PGI primitive logs samples during motion. A command alone does not confirm movement or contact. Cancellation after dispatch cannot interrupt the remaining jaw travel.

Rebuild the two primitives, wrist camera and skill together. Use trusted regular JSON files owned by the runtime user or root without group or other write access. Each write includes the task ID, both activation sessions and the installation digest. The skill checks the camera's arm session and calibration digests before using a frame.

Only an explicit visual rejection during the pregrasp check can request a guarded retreat. A transport error, timeout or invalid decision aborts the action without requesting another move. The skill rejects responses over 1 MiB, duplicate JSON fields, multiple choices and replies marked incomplete.

After the last observation or move, each action checks both sessions, fresh idle feedback, the enabled arm and workspace limits. It records the measured TCP pose. Before placing a held box, it compares the current pose with the recorded pick pose using the installed arrival tolerances (1 mm and 1 degree by default). Pick requires contact. Place and home require a fully open gripper. Supervise the load between actions.

## Interrupted actions

Pick and home take ownership under the task lock. Home releases it on success. Both command interfaces receive the task ID in `x-robonix-task-id`. Each request binds the current arm and PGI sessions. Place requires a verified pick, the original image and coordinates, matching calibration, a matching grasp pose and live contact. Keep the journal and its images between calls. Pick reserves room for all three actions under a 100-run limit. With more than 97 retained records, archive completed records offline before starting another task. Preserve any active task's files.

Cancellation and completion compete to publish a single result in the private run directory. A late cancel is declined once the worker publishes its result. Poll status until the action finishes. The skill advances the journal only after verifying the worker exit, result, task owner and both device sessions. It keeps `task-state.pending` beside the journal until the write and final device checks succeed.

If saving a cancellation fails, the skill still signals the worker and refuses to advance the task. An interrupted confirmation cannot authorize place. A new pick or home can start after the previous worker leaves, even if the journal still shows `RUNNING` or `FAILED`.

A cancel acknowledgment confirms receipt only. After cancellation or failure the skill waits up to ten seconds for both operations to finish, checks for PGI arrival or contact (`grip_status_raw` 1 or 2) and reads the arm's idle state and measured joint speeds. The [arm](../../../../primitives/arm/dobot_nova/README.md#command-checks) handles the controller stop. An unresolved operation or unconfirmed stop fails the action. The wrist camera owns its own cleanup. During deactivation the skill waits up to 15 seconds for the worker to exit. Cancellation cannot undo a PGI write already delivered.

A failure ends the current request. Inspect the physical state before issuing another request. The skill never retries a command or continues to the next action automatically.

A new `place` request after a failed placement checks the original pick record against live feedback. The arm must still be at the verified grasp pose and the gripper must still hold the box. A confirmed release ends placement eligibility even if retreat or visual verification later fails.

A new `pick` or `home` checks live arm readiness, idle feedback, workspace, 200 mm TCP clearance and an initialized, idle, empty gripper. Home also requires the gripper to be fully open. A previous failure, cancellation or unknown outcome cannot by itself block either request. The skill preserves the original coordinates and image for place while the box is held.

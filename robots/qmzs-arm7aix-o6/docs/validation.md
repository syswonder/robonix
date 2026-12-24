# Full-robot validation record

Marking the robot as "Verified / Supported" on the catalog page requires verifiable evidence. This document records the acceptance results of this repository (manifest + robot configuration) on real hardware;
after each subsequent change to the manifest or URDF, or upgrade of a primitive/skill, append to "New records"; do not overwrite history.

## 2026-11-05 - Full-robot boot (all 8 packages launched)

- Platform: Jetson Orin NX / aarch64 / Ubuntu 22.04 / ROS 2 Humble / `rmw_zenoh_cpp`
- Launched: atlas(50051), soma(50091, `soma.yaml`), executor(50061), pilot(50071), liaison(50081),
  plus 4 primitives (`robot_description`, `arm7aix_controller`, `o6_hand`, `orbbec_camera`),
  2 services (`arm7aix_control`, `linker_hand_control`), and 2 skills (`hand_gesture`, `qmzs_grasp`)
- Evidence: deployment log `logs/rbnx.log` (multiple boot/shutdown rounds on 2026-11-05, including normal start/stop records for both services)
- Conclusion: **Pass**

## 2026-11-05 - Real-robot grasping (`qmzs_grasp` pick)

- Perception: fixed Orbbec Gemini 336L, desktop homography `calibration.json`; fixed flange Z = 110 mm,
  orientation taken from `grasp_orientation.json`
- Flow: `pick` (VLM locates the green block) -> hand opens -> hover at `target z + approach_height_m` -> descend ->
  O6 fist closes -> settle -> lift. **The green block is grasped and lifted off the desktop**
- Evidence: 23 s / 1280x720 runtime recording (retained by the maintainer)
- Conclusion: **PASS (grasp phase)**; the same flow reused by `grab` holds as well
- `home` reset: verified. `home_joints` is not configured in the manifest (kept as `[]`), so Robonix automatically resolves the **zero pose (initial state)**
  as the home target; resetting to the initial pose works normally.
- Not covered: `place`, `release`, and multi-object/failure-retry paths. In this skill the O6 interface is open-loop
  (`hand_open_settle_s` / `hand_close_settle_s`; it does not read `get_state`), so during normal use visually confirm the fingers and the object.

## 2026-11-05 - Build and unit tests

- `./build.sh`: all packages build successfully; 9 unit tests pass; syntax checks pass for 45 files
- Conclusion: **Pass** (no real-robot motion was performed; independent of the grasping record above)

## 2026-11-06 - On-site debugging session

- On-site integration: multiple full-robot boot/shutdown rounds succeeded; no blocking errors in services or skills
- Known non-blocking warnings: `Package database sync failed: Failed to write database: ~/.robonix/packages/db.json`
  (catalog sync write failure; does not affect local startup); `arm7aix_control`'s `on_shutdown` returns `None`, which adds
  one extra warn line at shutdown (does not affect operation; to be fixed in the service later)

## New record template

```markdown
## YYYY-MM-DD - <one-line description>

- Commit: `robot-qmzs-arm7aix@<commit>`
- Primitive/skill versions: arm7aix_controller@<branch/commit>, o6_hand@..., orbbec_camera@...,
  qmzs_grasp@v0.1.3, hand_gesture@...
- Platform: ... Calibration: calibration.json date, pixel_to_pose residual <= __ mm
- Startup: `./build.sh` / `rbnx boot` results
- Features: get_state / snapshot / detect_object / pixel_to_pose / pick / place / release / home /
  hand fist / open / gesture_dance -- mark each item as passed or not covered
- Evidence: log excerpts, screenshots, recording locations
- Conclusion: pass / partial pass (state the items that did not pass)
```

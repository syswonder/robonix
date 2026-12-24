---
description: Follow an external map-frame reference route with live obstacle avoidance and confirmed stopping.
---

# Outdoor navigation execution

Provides `robonix/service/navigation_outdoor/{follow_reference,status,cancel,stop}` over gRPC/MCP and `costmap` over ROS2. The provider uses the shared `robonix/lifecycle/driver`.

## Speed changes

Use `get_speed_limit` to read both current limits and the common ceiling in m/s. For a change the user must explicitly name flat ground (`terrain="flat"`) or stairs (`terrain="stairs"`). If the user only says “set the speed to 0.6” or “make it faster”, ask “Do you want to change the flat-ground speed or the stairs speed?” and do not write either value. Never infer terrain from current gait or use shell commands to change speed.

Use `set_speed_limit(terrain, speed_mps)` with metres per second, not percentages. `adjust_speed(terrain, direction)` accepts `faster`, `slower` or `normal` for that terrain only. For two explicitly named settings, issue two sequential calls. Check `ok`, then read back both limits. Settings last until service restart and never start navigation. Report rejection or unavailable feedback rather than claiming success.

## Routes

For natural-language outdoor destinations, read Scene's `list_outdoor_targets` and call `resolve_outdoor_target` for the selected target. Pass its `execution_json` unchanged as `follow_reference.request_json`. Executor tracks the accepted run with `follow_reference/status` and stops it with `follow_reference/cancel` when the user cancels the plan. Report arrival after the navigation run succeeds.

`follow_reference(request_json)` accepts a JSON object with `frame_id: map`, finite `reference_path` points, `goal`, and a 32-character lowercase hex `request_id`. Optional `arrival_tolerance_m` and `localization_grade` override task policy. The final reference point must equal the exact goal; yaw is optional. Reuse request_id only for an identical execution. A new execution cancels its predecessor and waits for its measured stop before owning motion.

Poll `status(run_id)` after acceptance. `succeeded` means final goal and measured standstill passed; intermediate reference points are not stopping goals. `cancel` acceptance is not stop confirmation. `stop` deactivates and waits for fresh measured standstill; Driver activation is required to resume.

Consumes front lidar `robonix/primitive/lidar/lidar3d` and a deployment-selected robonix/service/localization/odom provider. The latter can carry RTK Doppler/WIT-generated Odometry; manufacturer `/ODOM` is explicitly rejected. Localization readiness is discovered from the same localization service; TF and optional chassis readiness are bound by deployment config. No static occupancy map is required. Sensor and feedback streams remain ROS2, not MCP.

No business road planner, scene, UI, raw GNSS/IMU driver, lidar driver or chassis activation is owned by this service. Only the bound output topic can carry velocity; default is `/robonix/nomotion/outdoor_cmd_vel`. No reverse/lateral movement; only front lidar is supported. The current near-range filter is compatibility behavior, not a validated body/leg filter. Pit/step/rear sensing is not implemented.

With `provider_ids.chassis`, navigation resolves `robonix/primitive/chassis/status` and, when enabled, the same provider's `gait_in` v2. ROS String requests carry `flat` or `stairs`, never a device number. Only a fresh report with the matching measured gait and motion readiness can release motion. A route's interval `gait` is semantic. Any legacy `gait_code` is provenance, not a command. The mapping service validates survey metadata before publishing a route. For wheels configure `gait_switching_enabled: false` and use mapping's wheeled profile; unsupported roads must be removed during planning, not by stripping intervals from an arbitrary route.

The local operator panel may use gRPC `snapshot` (global, local or cloud) and `calibrate_heading` (prepare, token-confirmed start, cancel). These operations are not offered to the model. The deployed bridge listens on loopback. Scene uses Atlas, not the worker's private HTTP server.

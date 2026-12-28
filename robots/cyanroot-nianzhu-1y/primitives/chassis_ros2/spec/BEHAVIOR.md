# Slamware chassis primitive: behavior specification

Version 1. This file and everything under `tests/conformance/` are shared verbatim by every Slamware chassis package (C++ SDK backend and ROS 2 node backend). A change here is a change for all of them; copy it byte for byte.

Each rule has an id (for example `M5`). The conformance suite names its tests after these ids, so a failing test points at the rule it checks.

Words used below:

- **must** is a hard rule; the conformance suite checks it.
- **backend** is the part of a package that talks to the chassis (vendor SDK, vendor ROS 2 node, or the fake chassis used by the tests).
- **direct motion** is motion started by `move` or `twist_in`.
- **stop command** is a velocity of zero on both axes plus whatever brake the backend offers.

## 1 Contracts

Every package declares exactly these Robonix contracts and no others. It does not declare a Driver contract; the framework supplies the shared lifecycle.

| Contract id                                  | Mode              |
| -------------------------------------------- | ----------------- |
| `robonix/primitive/chassis/move`             | rpc               |
| `robonix/primitive/chassis/odom`             | topic_out         |
| `robonix/primitive/chassis/twist_in`         | topic_in          |
| `robonix/primitive/lidar/lidar`              | topic_out         |
| `robonix/primitive/imu/imu`                  | topic_out         |
| `robonix/primitive/health/state`             | rpc               |
| `robonix/primitive/health/stream`            | rpc_server_stream |
| `robonix/service/navigation/navigate`        | rpc               |
| `robonix/service/navigation/navigate/status` | rpc               |
| `robonix/service/navigation/navigate/cancel` | rpc               |
| `robonix/service/navigation/set_speed_limit` | rpc               |
| `robonix/service/navigation/get_speed_limit` | rpc               |
| `robonix/service/navigation/adjust_speed`    | rpc               |
| `robonix/service/map/pose`                   | topic_out         |
| `robonix/service/map/occupancy_grid`         | topic_out         |
| `robonix/service/map/save_map`               | rpc               |
| `robonix/service/map/load_map`               | rpc               |
| `robonix/service/map/list_maps`              | rpc               |
| `robonix/service/map/delete_map`             | rpc               |
| `robonix/service/map/switch_mode`            | rpc               |
| `robonix/service/map/get_mode`               | rpc               |
| `robonix/service/map/get_pose`               | rpc               |
| `robonix/service/map/pose_estimate`          | rpc               |
| `robonix/service/map/reset_map`              | rpc               |

Request and reply fields follow the contract IDL files in the Robonix `capabilities/` tree. Where the IDL leaves a choice open, this file decides it.

## 2 Conformance harness

The conformance suite never imports a package by name. Each package provides, in its own `tests/conftest.py` (not shared), two pytest fixtures:

- `chassis`: a facade already initialized with an empty configuration (all defaults) and activated, backed by the fake chassis and a virtual clock.
- `bare_chassis`: the same facade, constructed but not initialized.

A package may build `chassis` from `bare_chassis`, so a test requests one of the two fixtures, never both.

The facade is a thin, synchronous view of the package's contract layer. It must call the same code the Robonix adapter calls; it must not re-implement rules. Replies are plain `dict`s whose keys are the reply field names of the matching IDL, unless stated otherwise.

### 2.1 Lifecycle

| Method              | Reply                                                                          |
| ------------------- | ------------------------------------------------------------------------------ |
| `init(config=None)` | `{ok, state, error}`; `state` is `"inactive"` on success, `"error"` on failure |
| `activate()`        | `{ok, state, error}`; `state` is `"active"` on success                         |
| `deactivate()`      | `{ok, state, error}`; `state` is `"inactive"` on success                       |
| `shutdown()`        | `{ok, state, error}`; `state` is `"terminated"` on success                     |
| `state()`           | one of `"registered"`, `"inactive"`, `"active"`, `"terminated"`                |
| `config()`          | the effective configuration `dict` (section 4 keys at least)                   |

### 2.2 Time

| Method                    | Meaning                                                                                                                                                   |
| ------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `now()`                   | virtual time in seconds                                                                                                                                   |
| `advance(seconds)`        | move virtual time forward in steps of `control_period_sec`; after each step run the periodic task once (twist watchdog, navigation polling, e-stop watch) |
| `schedule(delay_sec, fn)` | call `fn()` once when virtual time reaches `now() + delay_sec`, including while a `move` call is waiting inside its control loop                          |

The contract layer must read time only from the injected clock and must wait only through it, so that `move` runs to completion inside one call without real sleeping.

### 2.3 Contract calls

| Method                                                                                                                       | Contract           | Reply                                                                                                                     |
| ---------------------------------------------------------------------------------------------------------------------------- | ------------------ | ------------------------------------------------------------------------------------------------------------------------- |
| `move(linear_x=0, linear_y=0, linear_z=0, angular_x=0, angular_y=0, angular_z=0, duration_sec=0, forward_m=0, rotate_deg=0)` | move               | the status JSON of section 5, parsed                                                                                      |
| `twist(linear_x=0, linear_y=0, linear_z=0, angular_x=0, angular_y=0, angular_z=0)`                                           | twist_in           | `None`                                                                                                                    |
| `odom()`                                                                                                                     | odom               | `{frame_id, child_frame_id, x, y, yaw, vx, vy, wz}` or `None` when not published                                          |
| `scan()`                                                                                                                     | lidar              | `{frame_id, angle_min, angle_max, angle_increment, range_min, range_max, ranges}` or `None`                               |
| `imu()`                                                                                                                      | imu                | `{frame_id, orientation, orientation_covariance, angular_velocity, linear_acceleration}` (tuples of 4, 9, 3, 3) or `None` |
| `health_state()`                                                                                                             | health/state       | `HealthState` as a dict; `readings` is a list of dicts                                                                    |
| `navigate(x, y, yaw, frame_id="map")`                                                                                        | navigate           | `{accepted, run_id, detail}`                                                                                              |
| `nav_status(run_id="")`                                                                                                      | navigate/status    | `{known, state, detail}`                                                                                                  |
| `nav_cancel(run_id="")`                                                                                                      | navigate/cancel    | `{accepted, detail}`                                                                                                      |
| `set_speed_limit(percentage, run_id="", persist=False)`                                                                      | set_speed_limit    | IDL reply                                                                                                                 |
| `get_speed_limit()`                                                                                                          | get_speed_limit    | IDL reply                                                                                                                 |
| `adjust_speed(direction, run_id="", persist=False)`                                                                          | adjust_speed       | IDL reply                                                                                                                 |
| `map_pose()`                                                                                                                 | map/pose           | `{frame_id, x, y, theta}` or `None`                                                                                       |
| `occupancy_grid()`                                                                                                           | map/occupancy_grid | `{frame_id, resolution, width, height, origin_x, origin_y, data}` or `None`                                               |
| `save_map(map_id, note="")`                                                                                                  | save_map           | `{ok, map_id, detail}`                                                                                                    |
| `load_map(map_id, mode="localization", pose=None)`                                                                           | load_map           | `{ok, detail}`; `pose` is `(x, y, theta)` or `None`                                                                       |
| `list_maps()`                                                                                                                | list_maps          | `{ok, detail, maps_json}`; `maps_json` stays a string                                                                     |
| `delete_map(map_id)`                                                                                                         | delete_map         | `{ok, map_id, detail}`                                                                                                    |
| `switch_mode(mode)`                                                                                                          | switch_mode        | `{ok, detail}`                                                                                                            |
| `get_mode()`                                                                                                                 | get_mode           | `{ok, mode, detail}`                                                                                                      |
| `get_pose()`                                                                                                                 | get_pose           | `{ok, x, y, theta, frame_id, detail}`                                                                                     |
| `pose_estimate(x, y, theta, cov_xy=0.0, cov_theta=0.0)`                                                                      | pose_estimate      | `{ok, detail}`                                                                                                            |
| `reset_map()`                                                                                                                | reset_map          | `{ok, detail}`                                                                                                            |

Topic methods (`odom`, `scan`, `imu`, `map_pose`, `occupancy_grid`) return the message the package would publish right now, or `None` when it would publish nothing.

### 2.4 Fake chassis controls

| Method                                 | Meaning                                                                                                                                                                                                                                                                                                                      |
| -------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `last_velocity()`                      | `(vx, vy, wz)` last sent to the fake chassis; a stop command reads `(0.0, 0.0, 0.0)`                                                                                                                                                                                                                                         |
| `velocity_log()`                       | list of `(t, vx, vy, wz)`, one entry per command sent, oldest first                                                                                                                                                                                                                                                          |
| `fake_set(**fields)`                   | set fake chassis state; fields: `estop` (bool), `battery_percent`, `voltage`, `charging` (bool), `faults` (list of str), `connected` (bool; `False` makes every backend call fail), `scan_points` (list of `(angle_rad, range_m, valid)`), `nav_max_mps` (navigation speed ceiling the chassis reports; `None` reports none) |
| `fake_finish_navigation(success=True)` | make the fake chassis report the current navigation goal as reached (`True`) or failed (`False`)                                                                                                                                                                                                                             |
| `fake_state()`                         | `{nav_goal, nav_speed_mps, map_mode, map_pose, stop_calls}`; `nav_goal` is `(x, y, yaw)` or `None`; `map_pose` is `(x, y, theta)`                                                                                                                                                                                            |

The fake chassis integrates commanded velocities over virtual time, so `odom()` and `map_pose()` follow the motion. Its map frame starts aligned with its odom frame. It reports a navigation speed ceiling of 0.5 m/s, starts in `"localization"` mode, connected, e-stop released, battery at 80 percent, voltage and remaining time unknown. Its IMU reports angular velocity and linear acceleration but no orientation. Its live occupancy grid has at least one cell that is not -1 until `reset_map` clears it.

## 3 Lifecycle and errors

- **L1** `init` validates the configuration (section 4) and connects the backend. An invalid configuration must fail with `ok == False` and an `error` that names the offending key; the state stays `"registered"`, and `init` may be called again.
- **L2** Unknown configuration keys must be rejected (a typo in a limit must not fall back silently to a default).
- **L3** Only `"active"` accepts motion, navigation, and map commands. In other states they are refused (`move` reports `rejected`, except a stop request, see M7; `twist_in` messages are dropped; rpc replies carry `accepted == False` or `ok == False`) and topics publish nothing. Read-only rpcs (`health/state`, `get_speed_limit`, `navigate/status`) answer in every state after a successful `init`.
- **L4** `deactivate` and `shutdown` must end all motion: running `move` returns `stopped`, the active navigation run becomes `cancelled`, twist control ends, and a stop command is sent.
- **L5** Backend errors never escape as exceptions. RPC replies report them in `detail` (or `error`); a running `move` sends a stop command and reports `failed`; topics publish nothing; `health/state` adds the reading `fault:backend_unavailable`.

## 4 Configuration

All keys below are accepted by every package with these defaults. Packages may accept more keys of their own. Rows marked **safety** must be reviewed before the first real-hardware use; users may lower them, and raising them is at the user's own risk.

| Key                         | Default       | Unit  | Kind   | Meaning                                                                  |
| --------------------------- | ------------- | ----- | ------ | ------------------------------------------------------------------------ |
| `max_linear_mps`            | 0.20          | m/s   | safety | speed of `forward_m` moves; cap for `move` and `twist_in` linear speed   |
| `max_angular_rps`           | 0.30          | rad/s | safety | speed of `rotate_deg` moves; cap for `move` and `twist_in` angular speed |
| `max_forward_m`             | 2.0           | m     | safety | largest allowed `abs(forward_m)`                                         |
| `max_rotate_deg`            | 360.0         | deg   | safety | largest allowed `abs(rotate_deg)`                                        |
| `default_move_duration_sec` | 1.0           | s     | safety | velocity-mode duration when `duration_sec == 0`                          |
| `max_move_duration_sec`     | 10.0          | s     | safety | largest allowed velocity-mode `duration_sec`                             |
| `twist_timeout_sec`         | 0.5           | s     | safety | twist watchdog timeout                                                   |
| `control_period_sec`        | 0.05          | s     | tuning | control loop and periodic task period                                    |
| `nav_max_linear_mps`        | null          | m/s   | safety | navigation speed ceiling; null uses the ceiling the chassis reports      |
| `nav_default_percentage`    | 50.0          | %     | safety | starting navigation speed, percent of the ceiling                        |
| `nav_min_percentage`        | 10.0          | %     | safety | lowest settable navigation speed percentage                              |
| `nav_step_percentage`       | 10.0          | %     | safety | `adjust_speed` step, percentage points                                   |
| `scan_angle_increment_deg`  | 1.0           | deg   | tuning | laser scan bin width                                                     |
| `scan_range_min_m`          | 0.05          | m     | tuning | shortest valid laser range                                               |
| `scan_range_max_m`          | 25.0          | m     | tuning | longest valid laser range                                                |
| `odom_frame`                | `"odom"`      |       | naming | odometry frame                                                           |
| `base_frame`                | `"base_link"` |       | naming | robot body frame                                                         |
| `map_frame`                 | `"map"`       |       | naming | map frame                                                                |
| `laser_frame`               | `"laser"`     |       | naming | laser frame                                                              |
| `imu_frame`                 | `"imu_link"`  |       | naming | IMU frame                                                                |

- **C1** Speeds, distances, angles, and durations must be finite and greater than zero; `default_move_duration_sec <= max_move_duration_sec`; `0 < nav_min_percentage <= nav_default_percentage <= 100`; `0 < nav_step_percentage <= 100`; `nav_max_linear_mps` is null or greater than zero; `scan_range_min_m < scan_range_max_m`; frame names are non-empty strings. Anything else fails `init` (L1).

## 5 move

The reply is a JSON object (the `status` string of the IDL) with these keys:

| Key           | Type   | Meaning                                                                                    |
| ------------- | ------ | ------------------------------------------------------------------------------------------ |
| `ok`          | bool   | true only for `completed`, and for a stop request                                          |
| `status`      | string | `completed`, `stopped`, `preempted`, `rejected`, or `failed`                               |
| `mode`        | string | `forward`, `rotate`, `velocity`, or `stop`                                                 |
| `detail`      | string | why, when `ok` is false; may be empty otherwise                                            |
| `applied`     | object | `{linear_x, angular_z, duration_sec}` actually commanded; zeros when nothing was commanded |
| `clamped`     | bool   | true when a velocity was reduced to its cap                                                |
| `elapsed_sec` | number | virtual time the call spent moving                                                         |
| `ignored`     | list   | names of non-zero fields that the chosen mode ignores                                      |

- **M1 Mode.** `forward_m != 0` selects `forward`; else `rotate_deg != 0` selects `rotate`; else any non-zero `linear_*` or `angular_*` selects `velocity`; else the call is a stop request (`stop`). `forward` uses only `forward_m`, `rotate` only `rotate_deg`, `velocity` only `linear_x`, `angular_z`, and `duration_sec`, and `stop` uses none. Non-zero fields the chosen mode does not use are listed in `ignored`, in IDL field order (`velocity` rejects them instead, M2).
- **M2 Validation.** The call is `rejected`, with nothing commanded and nothing preempted, when: any field is not finite; `duration_sec < 0`; in `forward`, `abs(forward_m) > max_forward_m`; in `rotate`, `abs(rotate_deg) > max_rotate_deg`; in `velocity`, any of `linear_y`, `linear_z`, `angular_x`, `angular_y` is non-zero, or `duration_sec > max_move_duration_sec`.
- **M3 State.** A non-stop call is `rejected` when the provider is not active, when the backend reports the e-stop engaged, or when a navigation run is active (detail tells the caller to cancel navigation or send a stop).
- **M4 Speeds.** `forward` drives at `sign(forward_m) * max_linear_mps` for `abs(forward_m) / max_linear_mps` seconds. `rotate` turns at `sign(rotate_deg) * max_angular_rps` for `radians(abs(rotate_deg)) / max_angular_rps` seconds (positive is counter-clockwise). `velocity` clamps `linear_x` to `[-max_linear_mps, max_linear_mps]` and `angular_z` to `[-max_angular_rps, max_angular_rps]` (setting `clamped`) and runs for `duration_sec`, or `default_move_duration_sec` when it is 0.
- **M5 Execution.** An accepted call preempts any running `move` and ends twist control, then sends its velocity every `control_period_sec` until its duration has elapsed, then sends a stop command and returns `completed`. The call returns only after it has finished; it never leaves the chassis moving on return, except when a newer command took over (M6).
- **M6 Interruptions.** A running call ends early with: `preempted` when a newer `move`, a `twist_in` message, or a `navigate` call takes over (it sends no stop command; the newer command owns the chassis); `stopped` when a stop request, `deactivate`, `shutdown`, or a backend e-stop report ends it (a stop command is sent); `failed` when the backend raises (a stop command is attempted). `ok` is false in all three.
- **M7 Stop request.** A stop request is never rejected. It preempts a running `move`, cancels the active navigation run (state `cancelled`), ends twist control, sends a stop command when the backend is reachable, and returns `ok == True`, `status == "stopped"`, `mode == "stop"`. This holds with the e-stop engaged and in any lifecycle state.

## 6 twist_in

- **T1** Only `linear.x` and `angular.z` are used; other components are ignored.
- **T2** A non-finite `linear.x` or `angular.z` is treated as zero.
- **T3** `linear.x` is clamped to `max_linear_mps` and `angular.z` to `max_angular_rps` in magnitude.
- **T4** A message is dropped (nothing is sent) when the provider is not active, when the backend reports the e-stop engaged, or when a navigation run is active.
- **T5** An accepted message preempts a running `move` and sends its velocity to the chassis at once. An all-zero message sends a stop command and ends twist control.
- **T6 Watchdog.** When the latest accepted non-zero message is older than `twist_timeout_sec`, a stop command is sent once and twist control ends. The stop happens no later than `twist_timeout_sec + control_period_sec` after that message.

## 7 Sensors and health

- **O1** `odom` uses `odom_frame` and `base_frame`; `yaw` is in `(-pi, pi]`; `vx`, `vy`, `wz` are body-frame velocities.
- **S1** `lidar` publishes `sensor_msgs/LaserScan` with `angle_increment = radians(scan_angle_increment_deg)`, `n = round(2 * pi / angle_increment)` bins, `angle_min = -pi`, `angle_max = angle_min + (n - 1) * angle_increment`, `range_min` and `range_max` from the configuration, and `frame_id = laser_frame`.
- **S2** Each raw point is wrapped to `[-pi, pi)` and falls into bin `floor((angle - angle_min) / angle_increment)` (clamped to `[0, n - 1]`). A bin keeps the shortest valid range. A point is valid when the backend marks it valid and its range lies within `[range_min, range_max]`. A bin with no valid point reads `+inf`.
- **I1** `imu` uses `imu_frame`. When the backend has no orientation, `orientation` is `(0, 0, 0, 1)` and `orientation_covariance[0] == -1`.
- **H1** `health/state` reports `voltage` (V, -1 when unknown), `charging`, `remaining_s` (-1 when unknown), and `readings`: first a reading named `battery` carrying `battery_percent` and `voltage` (-1 when unknown); then a reading named `estop` while the backend reports the e-stop engaged; then one reading named `fault:<code>` per active fault. Fields that do not apply read -1.
- **H2** `health/stream` sends the same `HealthState` periodically; it is not exercised by the conformance suite.
- **H3** When the backend reports the e-stop engaged, a running `move` stops (M6) and the active navigation run fails (N6), at the next periodic task. Packages whose backend cannot report the e-stop never trigger H3.

## 8 Navigation

- **N1** `navigate` is refused (`accepted == False`) when the provider is not active, when the backend reports the e-stop engaged, when the navigation speed ceiling is unknown, when `frame_id` is neither empty nor `map_frame`, or when `x`, `y`, `yaw` are not finite.
- **N2** An accepted goal preempts a running `move` (M6) and ends twist control; supersedes the previous active run (its state becomes `cancelled`, detail `superseded`); gets a new non-empty `run_id`; and starts the backend at the effective navigation speed.
- **N3** States are `navigating`, then exactly one of `success`, `failed`, `cancelled`, `timeout`. A run reaches `success` or `failed` when the backend reports so; terminal states never change.
- **N4** `navigate/status` with an empty `run_id` reads the most recent run; an unknown `run_id` gives `known == False` and an empty `state`.
- **N5** `navigate/cancel` with an empty `run_id` targets the most recent run. A `navigating` run is cancelled on the backend and becomes `cancelled` (`accepted == True`). A finished or unknown run gives `accepted == False`.
- **N6** A backend e-stop report or a backend error during a run makes the run `failed`.
- **N7** A stop request (M7), `deactivate`, and `shutdown` make the active run `cancelled`.

## 9 Navigation speed

- **V1** The ceiling is `nav_max_linear_mps` when set, otherwise what the chassis reports. When neither exists, `get_speed_limit` reports `available == False` and `set_speed_limit` / `adjust_speed` are refused.
- **V2** The session percentage starts at `nav_default_percentage`. The effective percentage is the active run's goal override when it has one, otherwise the session percentage. `effective_linear_speed_mps` is `ceiling * effective_percentage / 100`.
- **V3** `set_speed_limit` refuses (`accepted == False`) a percentage that is not finite or lies outside `[nav_min_percentage, 100]`. With `persist == True` it sets the session percentage (`scope == "session"`, `run_id` ignored). Otherwise it sets the goal override of the target run (`scope == "goal"`): `run_id`, or the most recent run when empty; the target must be `navigating`, else the call is refused.
- **V4** `adjust_speed` accepts `faster`, `slower`, `normal`; anything else is refused. The target scope follows V3. Starting from the current value of that scope (for a goal without an override, the session percentage), `faster` adds `nav_step_percentage` up to 100, `slower` subtracts it down to `nav_min_percentage`, and `normal` sets `nav_default_percentage`.
- **V5** `changed` is true when the effective percentage changed. Every reply carries the resulting `effective_percentage`, `effective_linear_speed_mps`, `scope`, and `run_id`.
- **V6** When the effective speed changes during a run, the new speed is sent to the backend at once. A goal override ends with its run; the session percentage then applies again.
- **V7** `get_speed_limit` reports `available`, the ceiling as `max_linear_speed_mps`, `default_percentage`, `min_percentage`, `step_percentage`, and the current effective values; `scope` is `goal` when an active run has an override, else `session`; `run_id` is the active run or empty.

## 10 Map

- **P1** A `map_id` is sanitized by replacing every character outside `[A-Za-z0-9_-]` with `_` and keeping at most 64 characters. An empty result is refused. Replies carry the sanitized id.
- **P2** `save_map` stores the live map under the id (replacing an existing one), with `note` as metadata. It is allowed while the robot moves.
- **P3** `list_maps` returns a JSON array sorted by `map_id`. Each entry has `map_id`, `has_spatial_artifact`, `spatial_ok`, `artifact_size` (bytes), `has_preview`, `updated` (UTC, `YYYY-MM-DDTHH:MM:SSZ`), and `meta` (`{"note": ...}`).
- **P4** `delete_map` removes a saved map; an unknown id gives `ok == False`. It never changes the live map.
- **P5** `load_map`, `switch_mode`, `pose_estimate`, and `reset_map` change the live map or pose and are refused while the robot moves: a running `move`, active twist control, or an active navigation run.
- **P6** `load_map` treats an empty `mode` as `localization`; `mode` must be `localization` or `mapping`; the id must exist. It loads the map, sets the mode, and with `pose` set seeds that pose.
- **P7** `switch_mode` accepts only `mapping` and `localization`. `get_mode` reports the mode in effect.
- **P8** `get_pose` and `map/pose` report the pose in `map_frame`, theta in `(-pi, pi]`.
- **P9** `pose_estimate` refuses non-finite values and negative covariances (0 means the backend default), then seeds the pose.
- **P10** `reset_map` clears the live map and keeps every saved map.
- **P11** `occupancy_grid` uses `map_frame`; `len(data) == width * height`; cells read -1 (unknown) or 0 to 100.
- **P12** All map rpcs require the provider active (L3).

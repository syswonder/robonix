# Robonix Outdoor Navigation Service

**English** | [Chinese](README-zh.md)

This service executes an ordered outdoor reference route supplied by Scene or another client. It uses Nav2 and live sensor data to plan locally, avoid obstacles and send guarded velocity commands to an external chassis. Outdoor Mapping provides the reference route, Outdoor Localization supplies pose and readiness, and Scene binds the loaded map and presents task progress.

## Deployment configuration

Add outdoor navigation to your robot deployment manifest (`robonix_manifest.yaml`):

```yaml
service:
  - name: navigation_outdoor
    path: ${ROBONIX_SOURCE_PATH}/services/navigation_outdoor
    config:
      params_file: config/nav2_outdoor_params.yaml
      provider_ids:
        localization: localization_outdoor
        mapping: mapping_outdoor
        chassis: chassis
```

All accepted fields, types, defaults, and constraints are defined in [`config.spec`](config.spec).

## Build and deploy

Use Ubuntu 22.04 with ROS 2 Humble, a Robonix runtime whose central catalog includes the outdoor navigation contracts, and the Nav2 planner, controller, Regulated Pure Pursuit controller, velocity smoother and lifecycle manager packages. The lidar projection uses `pointcloud_to_laserscan`. Install the Robonix API, NumPy, PyYAML, Pillow and the package's `robonix` Python extra in a ROS-compatible environment.

```bash
source /opt/ros/humble/setup.bash
bash scripts/build.sh
```

The build generates gRPC/MCP bindings. Set `OUTDOOR_SERVICE_PYTHON` if the service should use a specific ROS-compatible Python. Merge the [deployment example](config/deployment.example.yaml) into the robot's manifest and copy the [Nav2 parameter example](config/nav2_params.example.yml) to the deployment. Set `params_file` relative to the deployment manifest. In the deployment directory, run `rbnx build -f robonix_manifest.yaml`, then `rbnx boot -f robonix_manifest.yaml`. The bridge starts first and Driver INIT resolves dependencies and launches the navigation stack.

| Configuration                                    | What to check                                                                                                                                                                              |
| ------------------------------------------------ | ------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------ |
| `provider_ids.cloud`                             | The live lidar provider, its frame and the sensor-to-body TF.                                                                                                                              |
| `provider_ids.localization`                      | The provider for ROS odometry and localization readiness. `topic_remap` can explicitly bind individual topics.                                                                             |
| TF and odometry                                  | A fresh `map → odom → base_link` chain and velocity feedback. Disable competing TF publishers.                                                                                             |
| `velocity_output_topic`, `policy.motion_enabled` | The default is a non-motion topic, `/robonix/nomotion/outdoor_cmd_vel`, with motion disabled. For live execution, bind the actual chassis input and verify the configuration and feedback. |

### Optional Ranger Mini V3 controller

Use the [Ranger service entry](config/deployment.ranger.yaml) with the bundled [Nav2 parameters](config/nav2_params.ranger.yml). The standard profile keeps stock DWB.

1. The service lives at `services/navigation_outdoor` in the Robonix source tree. Replace the `outdoor_execution` entry in the robot manifest's `service` list with the one supplied. The entry expects Atlas providers `mid360_lidar` and `localization_outdoor`, plus `/outdoor/tf` and `/tf_static`.
2. Install colcon, a C++17 compiler and `ros-humble-nav2-dwb-controller`. Run `OUTDOOR_BUILD_RANGER_DWB=1 rbnx build -f robonix_manifest.yaml` from the deployment directory.
3. The entry disables motion and uses a non-motion topic. The recorded setup had no separate chassis status provider. Check the actual chassis, mount, calibration, feedback and command topic before enabling motion. Keep confirmed site settings specific to that robot.

The December 18 runtime used a 0.01 rad/s minimum for nonzero turns. The guard preserves zero and raises ±0.003 to ±0.01 rad/s. Ranger defaults to this floor unless `policy.min_angular_speed_rps` is set explicitly. Standard DWB defaults to zero. Leave both `FollowPath.min_speed_theta` and `policy.nav2_angular_deadband_rps` at zero. The Ranger profile keeps the worker stop threshold (0.10 m/s) separate from DWB (0.03 m/s), and the cloud transform tolerance (3 s) separate from Nav2 (0.2 s). Check `runtime.json` and `effective_nav2.yaml` in the run directory.

The entry enables both input options. Enable `ranger_mid360` only when the transform from `livox_frame` to `base_link` already includes the sensor height above ground. It rejects invalid zero returns and checks isolated weak returns on lines 2–3 in the front 1–2 m. Verify thin, dark obstacles on the actual installation.

`low_latency_inputs` keeps only the latest steering, velocity, localization and scan samples. It forwards valid scans immediately through the stair gate and caps only the web cloud preview at 4 Hz. Check `input_age_s` in status and task recordings. The Ranger profile uses a 0.14 s prediction delay for this pipeline. Measure the delay from the 20 Hz smoothed commands on `/navigation/controller_command` to the steering response before driving. Subscribe to `/experiment/controller_pose` to record the controller input pose.

On routes without gait intervals, the Ranger delay-aware controller selects the field planning policy. It splits simplified edges at most 4 m apart and joins NavFn legs up to about 6 m ahead. Each leg starts at the previous actual endpoint. Blocked ordinary stations can move within 1 m. The planner keeps detours without running the whole-grid goal search or straightening the result. Distant destinations stay on the route. If the current segment falls outside the live map or the map is 3 s old, execution waits for replanning.

Ranger defaults to a 200 × 200 m rolling grid at 0.1 m resolution. Explicit deployment values take precedence. Remove or replace the previous 20 m example before use.

## Route execution

- The supplied flat-ground example uses NavFn for local planning and DWB at 10 Hz for velocity control. The 10 Hz value is the controller loop frequency. The executor replans at `policy.replan_hz` (default 1 Hz, Lynx outdoor 2 Hz), or earlier when guidance changes or no path is active. It can keep the active controller path if the replanned route is effectively unchanged.
- Standard flat routes use the ordered projection and test progressively longer chords. `flat_lookahead_min_m` and `flat_lookahead_max_m` bound the preview (2–20 m by default). Keep the first sample at or beyond the minimum along-route distance even if it exceeds `flat_cut_tolerance_m` (0.5 m); otherwise extend until the next chord would exceed it. A smaller minimum favors bend fidelity; a larger one gives more room for detours. Only gait boundaries and the destination are mandatory. Stop at each gait boundary. Align with the outgoing leg only in confirmed flat gait: before entering stairs and after leaving them. Confirm standstill again before continuing.
- The chord selects a goal only. NavFn plans around obstacles using reachable in-grid proxies; a failed plan never falls back to driving the chord. A rolling origin may shift while planning if both maps remain fresh and the path stays inside the live window.
- `flat_speed_mps` and `stairs_speed_mps` are independent session defaults under one `max_speed_mps` ceiling. Use `get_speed_limit`, `set_speed_limit(terrain, speed_mps)` or `adjust_speed(terrain, direction)` over MCP or gRPC. A write requires `flat` or `stairs`.
- A route is bound to the loaded map's ID, version and origin when supplied. Scene validates map identity against Mapping before dispatch. A `base_link` reference route supports a calibrated GNSS antenna offset. Legacy antenna-reference routes retain the zero-offset compatibility checks.
- Optional legged gait transitions require explicitly annotated intervals, a chassis gait command endpoint and measured gait confirmation. The stairs profile tracks the reference through the stair interval and its buffers with local avoidance suspended. The speed guard continues to monitor real scans and localization freshness. The feature requires separate field verification for each chassis.
- When localization temporarily runs on inertial estimates, an active route may continue while localization remains ready. New routes await RTK. Arrival during an RTK outage waits for RTK confirmation, and recovery can release the old controller goal and trigger replanning.

## Interfaces

The central `robonix/service/navigation_outdoor` contracts provide `follow_reference`, `status`, `cancel` and `stop` over gRPC/MCP. The typed `follow_reference/status` and `follow_reference/cancel` contracts let Executor monitor or cancel the accepted run. `costmap` publishes a ROS 2 occupancy grid. See the [request and lifecycle reference](CAPABILITY.md).

A direct route request uses `frame_id: map`, a finite reference polyline of at most 4,096 points, a goal identical to its last point and a 32-character lowercase hexadecimal `request_id`. Reuse the ID for an identical request. A replacement route waits for the previous run to release motion control. Cancellation acknowledgement precedes stop confirmation. Report arrival once the run reports `succeeded`.

For semantic destinations, Pilot uses Scene's `list_outdoor_targets` and `resolve_outdoor_target`, then passes the returned `execution_json` as `follow_reference.request_json`. Executor tracks the resulting run. This Pilot-to-robot workflow still needs end-to-end field verification.

## Tests and diagnostics

```bash
source /opt/ros/humble/setup.bash
PYTHONPATH=. python3 -m pytest -q
```

See the [validation notes](docs/VALIDATION.md) for the scope of isolated tests, [Scene integration notes](docs/WEB_TESTING.md) for web integration and [recording instructions](docs/RECORDING.md) for collecting and retrieving run data.

# Deep Robotics Lynx S10 for Robonix

![Deep Robotics Lynx S10](assets/robot.jpg)

This repository adapts a Deep Robotics Lynx S10 wheeled-quadruped to Robonix for outdoor campus navigation. RTK GNSS and a 10-axis IMU provide the localization input; surveyed outdoor routes are stored as a road network, planned in the Scene web UI, and executed by a Nav2-based navigation service that uses a flat-wheel gait on pavement and a dedicated stairs gait. Live lidar costmaps keep obstacle avoidance active while the robot follows the route.

The deployment runs on the robot's Jetson under Ubuntu 22.04 and ROS 2 Humble.

## Deployment

Everything the robot boots lives in [`deploy/outdoor/`](deploy/outdoor/README.md); the deployment manifest is `deploy/outdoor/robonix_manifest.yaml`. The robot's own lidar primitive is under `primitives/lidar/`. The chassis, camera, GNSS, IMU and service packages come from the shared `primitives/` and `services/` directories of this repository (see below).

| Component            | Role                                                                                                                                                                |
| -------------------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| G70 GNSS driver      | RTK fixes, GNSS status and the NTRIP correction stream.                                                                                                             |
| WIT IMU driver       | 10-axis inertial measurements.                                                                                                                                      |
| Outdoor localization | RTK and inertial fusion; pose, heading and readiness for planning.                                                                                                  |
| Outdoor mapping      | Records surveyed routes, builds the road network and serves route plans.                                                                                            |
| Outdoor navigation   | Follows reference routes with NavFn + DWB on flat ground and Regulated Pure Pursuit on stairs, switches gait at surveyed boundaries and publishes path diagnostics. |
| Scene                | Web UI for loading maps, planning routes, dispatching tasks and viewing costmaps, path and progress.                                                                |

## Build and start

```bash
cd deploy/outdoor
source scripts/environment.sh
rbnx build -f robonix_manifest.yaml --no-update-check
bash scripts/start_navigation.sh
```

`start_navigation.sh` starts the services and the Scene web UI. It does not change the chassis mode, stand the robot or send a motion command; chassis control is selected explicitly in Scene (Details -> chassis control) and takes effect immediately.

Stop everything with:

```bash
bash scripts/stop_navigation.sh
```

The Scene page listens on the robot at port 50120 in this deployment (the active port is recorded in `run/scene.port`). To view it from another machine, keep a tunnel open:

```bash
ssh -p 6003 -N -o ExitOnForwardFailure=yes \
  -L 127.0.0.1:18080:127.0.0.1:50120 nvidia@<robot>
```

then open `http://127.0.0.1:18080/outdoor`.

## Running an outdoor route

1. Load the saved campus map in Scene and confirm localization reports a fixed RTK solution.
2. Select a destination and preview the route. Scene plans on the surveyed road network and shows the reference line before anything moves.
3. Execute the task. The navigation service follows the route, avoids obstacles from the live costmaps and changes gait at surveyed boundaries: flat before and after stairs, stairs on the step segments. Sharp corners are slowed down and aligned before the gait changes.
4. Watch progress, the executed path and the active costmaps in Scene. Cancelling a task stops the robot and requires a confirmed standstill.

The route tolerances in this deployment are the values measured on site; they are not generic defaults.

## Safety

- Boot never changes the chassis mode or posture and never sends motion.
- A separate velocity guard sits between the navigation service and the chassis. It checks localization freshness and the live scan in both flat and stairs modes; on stairs only the obstacle layer's marking of the steps themselves is disabled.
- The example configuration writes to a non-motion topic. The robot deployment binds the output to the chassis input and records that binding.
- Do not start an outdoor task without a fixed RTK solution and a person supervising the robot.

## Tests

Each component ships offline pytest suites. The deployment checks in [`deploy/outdoor/tests`](deploy/outdoor/tests) cover the manifest, the start and stop scripts and the Scene controls; they do not move the robot. The camera preview tool in [`tools/camera_view`](tools/camera_view) has its own tests.

## Related directories

- [`primitives/chassis/deep_robotics_lynx_s10/ros2`](../../primitives/chassis/deep_robotics_lynx_s10/ros2)
- [`primitives/camera/rtsp`](../../primitives/camera/rtsp)
- [`primitives/gnss/g70`](../../primitives/gnss/g70)
- [`primitives/imu/wit`](../../primitives/imu/wit)
- [`services/localization_outdoor`](../../services/localization_outdoor)
- [`services/mapping_outdoor`](../../services/mapping_outdoor)
- [`services/navigation_outdoor`](../../services/navigation_outdoor)

## Status

The surveyed campus route has been driven end to end on the physical robot. Stair segments are the most sensitive part and are tuned separately from the flat route. The Chinese files `lynx-operation-guide-zh.md` and `S10-software-development-guide-202607-zh.md` remain as hardware and protocol references.

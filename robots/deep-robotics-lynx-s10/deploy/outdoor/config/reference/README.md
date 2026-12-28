# Indoor straight-line configuration reference

`nav2_params_lite3_new.yml` and `navigate_new.xml` come from a colleague's indoor map navigation and are kept unchanged. These two files are not wired into the current outdoor start manifest.

Compared with the pre-cleanup `config/nav2_params_lite3.yml`, the main changes:

| Item                                    | Old -> new                                                         | Effect                                                                                      |
| --------------------------------------- | ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------- |
| Flat-ground controller                  | DWB -> RotationShim wrapping DWB                                   | Turn in place first when the new path has a large heading error, then drive forward         |
| Turn-in-place condition                 | Added 0.30 rad; the exit condition is configured to 0.12 rad       | Triggers at about 17°; check whether the installed Nav2 version supports the exit condition |
| Turn speed                              | Added 0.45 rad/s                                                   | Complete the turn in one place                                                              |
| Small-speed filter                      | `[0, 0, 0]` -> `[0.02, 0, 0.22]`                                   | Zero out very small forward and steering commands to reduce frequent small corrections      |
| GoalAlign weight                        | 0.3 -> 0                                                           | Reduce goal-alignment correction while moving                                               |
| Goal rotation weight, slowdown factor   | 1 -> 32; 1 -> 5                                                    | Strengthen deceleration and rotation near the goal                                          |
| Arrival tolerance                       | Position 0.15 -> 0.20 m; heading 0.15 -> 0.20 rad                  | Loosen the goal check; the rotation window is set separately to 0.25 m                      |
| No-progress wait                        | 10 -> 20 s                                                         | Give in-place turning time                                                                  |
| Behavior tree parameter name            | `default_bt_xml_filename` -> `default_nav_to_pose_bt_xml`          | Use Humble's single-goal navigation parameter name                                          |
| Global map                              | 24 m rolling window -> static map layer; 0.10 -> 0.05 m resolution | Relies on the indoor map `/map`                                                             |
| Global lidar obstacle/clearing distance | 6/8 -> 2.5/3 m                                                     | Adjust the real-time obstacle range of the map                                              |

The Theta\* planner, PathAlign=1.0, PathDist=0.8 and the absence of path smoothing were already in the old configuration. The XML lowers the route check frequency from 2 Hz to 1 Hz, keeps the condition "recompute only when the path is older than 10 seconds, the goal changes, or the path becomes invalid", and adjusts the map-clearing retry range. Recovery actions add in-place rotation and reversing, and the wait changes from 2 seconds to 5 seconds.

These configurations reduce frequent steering while driving straight and do not disable the chassis leg-lifting mechanism. The measured notes in the files were not re-tested in this check; the actual response and supported parameters must be verified on the Lynx.

Current outdoor configuration locations:

- `../outdoor_nav2.yaml`: the active Nav2 base parameters, referenced by `../../robonix_manifest.yaml`.
- `services/navigation_outdoor/outdoor_nav/service.launch.py` (under the main repository root): loads the base parameters and overrides speed, stop detection and obstacle-avoidance maps according to the deployment policy, writing `deploy/outdoor/run/navigation/effective_nav2.yaml`.
- The outdoor execution program calls the planning and following interfaces directly; it does not start `bt_navigator` and does not read this XML.

Future migrations of the straight-line policy should modify the outdoor configuration and execution program while preserving RTK+IMU localization, outdoor lidar obstacle avoidance and the stairs gait logic. The indoor files still contain `__ROBONIX_*__` placeholders in the odometry and XML paths and cannot be started directly. The stop and arrival thresholds must be confirmed first. This check did not modify the outdoor motion parameters, nor deploy or restart the Lynx services.

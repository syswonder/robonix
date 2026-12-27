# Lynx outdoor deployment

This directory (`robots/deep-robotics-lynx-s10/deploy/outdoor` in the main repository) holds the deployment manifest, site parameters, start scripts and offline tests. The lidar primitive is at `../../primitives/lidar`; the other primitives, localization, mapping, navigation and Robonix sources use the corresponding main-repository directories (`primitives/`, `services/`, `system/`).

After stopping existing services locally, do an incremental build from the main repository root. Maps, annotations, logs and private configuration are preserved.

On the Lynx, run from this directory:

```bash
bash scripts/start_navigation.sh
```

The script loads the environment and calls `rbnx boot`; it does not control the chassis. Chassis mode, gait and standing the robot up are performed manually by the user in the web UI under "Details -> chassis control".

Five seconds after start it reports the current reason once, without waiting for navigation to be ready. Scene loads the most recently saved sampled map by default; if the IMU is missing it retries in the background and the web UI keeps running. Executing navigation still requires the localization conditions to be met.

Stop with:

```bash
bash scripts/stop_navigation.sh
```

The script first sends `SIGINT` to the foreground launcher (equivalent to Ctrl+C) and waits up to 60 seconds for it to finish; if it is still running, it calls `rbnx shutdown` once; finally it checks for remaining service processes and, if any remain, lists their PIDs and returns non-zero without force-killing them. The launcher now replaces itself directly with Python via `exec`, so there is only one process and Ctrl+C no longer kills only the outer flock.

Do not run `rbnx shutdown` from another terminal while boot has not exited: two concurrent teardowns produce `shutdown refused ... stale/mismatched process groups`, and the state file is preserved.

Only `robonix_manifest.yaml` is currently used; actual motion and gait switching are allowed. The Scene port is read from `run/scene.port`, defaulting to `50108` on first start and changed by the sync script's `--scene-port` option. The web UI path is `/outdoor` and the camera page is `/cam`.

Outdoor programs run in ROS domain 80; robot communication runs in domain 0. Position and velocity come from outdoor localization; the robot's own `/ODOM` is not used. Lidar obstacle avoidance is enabled by default, and gait segments come from the recorded road. Nav2 parameters are in `config/outdoor_nav2.yaml`; the policy parameters in the manifest override the corresponding defaults. The colleague's indoor straight-line configuration is stored in [config/reference/](config/reference/README.md) and is not loaded by the current outdoor service. Maps and capture records are in `data/outdoor_mapping`; runtime logs are in `run`.

Mapping currently records raw RTK antenna coordinates. Navigation uses `estimator_mode: rtk` to read the same position directly, without inertial position fusion, position extrapolation or the 11 cm compensation. The IMU provides only heading and angular velocity and reuses the saved heading calibration; `antenna_xy_m: [-0.11, 0.0]` retains the mounting information. The position reference point must match between map and navigation.

First-time installation requires ROS, drdds, the lidar driver, Nav2 (including `nav2_rotation_shim_controller` for flat-ground turns), Rust, uv and this directory's `.venv`. GNSS correction parameters are in `config/gnss.base.yaml`, and the password is in `config/secrets.json` with mode 600; installation parameters and real stair behavior still need on-site verification.

## Robonix Client (optional)

Keep `bash scripts/start_navigation.sh` running in the first terminal. After confirming Scene opens, go to this directory in another terminal on the Lynx and choose one mode:

- No model: `python3 scripts/start_client.py`. Open http://127.0.0.1:7860/ in a browser -> Studio -> Outdoor Scene -> Direct. If using Proxy, switch to the outdoor map on the Scene home page. Pick points on the map, preview and execute. This mode does not provide text planning.
- Text tasks: prefer `config/secrets.json.pilot`, readable only by the current user (mode 600; the JSON fields are `UPSTREAM`, `MODEL` and `API_KEY`, read as a single group and passed only to Pilot). If the file is absent, configure `ROBONIX_VLM_UPSTREAM` (OpenAI-compatible API base URL), `ROBONIX_VLM_MODEL` and `ROBONIX_VLM_API_KEY` separately in the second terminal and run `python3 scripts/start_client.py --chat`. Use only a trusted model authorized to receive tasks and map context, and never write keys into the repository or command-line arguments. The Client connects to `127.0.0.1:51551`; first send "List only the locations available in the current outdoor map; do not execute navigation." After confirming the map, localization and site conditions, send a navigation task to the single matching location. Task acceptance does not mean arrival; check the final navigation state.

The Client, Gateway and task components listen only on localhost. Manual velocity control is disabled; **Scene execution and text tasks can still move the real robot**. The start script does not dispatch tasks or change mode or gait. First cancel on the task side and confirm the robot has stopped, then Ctrl+C to exit the Client, and finally stop navigation; closing the web page or exiting the Client is not a stop operation.

### Speed adjustment and target selection

The chassis config's `max_speed_mps` and `max_angular_speed_rps` are passed to navigation through manifest references, and the two-level chassis bridge, navigation guard and Nav2 use the same upper limits. Localization and mapping share the origin, and Scene and navigation share both arrival tolerances. The references are expanded when the Robonix manifest is resolved; YAML aliases are not used in ROS parameter files.

Specify the terrain explicitly in the Client conversation, for example "set the flat-ground speed to 0.5 m/s" or "restore the default stairs speed". The two speeds do not affect each other; on restart they are read from `flat_speed_mps` and `stairs_speed_mps`. An unverified stairs speed does not imply safe traversal. The flat-ground lookahead distance and corner-cutting tolerance are configured in the same manifest under `flat_lookahead_min_m`, `flat_lookahead_max_m` and `flat_cut_tolerance_m`.

### Simulation regression (without starting the real robot)

The real-robot simulation lives in a separate simulation workspace, not in this directory. After migration, start it following that workspace's instructions, then run `python3 scripts/start_client.py --simulation` from this directory. Confirm the simulated Atlas port **51651**, open a new conversation and send the `task` string from `tests/client_scenario/delivery-zh.yaml` (the Chinese phrase meaning "navigate to the delivery point"). Only this fixed test instruction is demonstrated; Robonix's built-in fake VLM returns a plan per `tests/client_scenario/delivery-zh.yaml`, with the location, map version and route coming from the live Scene rather than general semantic understanding. Simulation mode uses only mock-demo, the simulated chassis and ROS domain 176.

### Installing in a new environment

The workspace root must contain `robonix-client`, `robonix` and a built outdoor deployment. After the services have come to a stop, run from this directory:

```bash
source scripts/environment.sh
(cd "${ROBONIX_CLIENT_ROOT:-$ROBONIX_SOURCE_PATH/../robonix-client}" && uv sync --frozen --python 3.12 --no-dev)
(cd "$ROBONIX_SOURCE_PATH" && cargo build --locked --bin robonix-atlas --bin robonix-executor --bin robonix-pilot --bin robonix-liaison)
ROBONIX_GATEWAY_PYTHON=/usr/bin/python3 rbnx build -p "$ROBONIX_SOURCE_PATH/services/client_gateway" --no-update-check
```

# Unitree Go2

![Unitree Go2](assets/robot.jpg)

Use the quadruped profile for a Go2 with the matching sensor layout. The [model](urdf/go2_robonix.urdf), calibration and chassis settings belong to this robot. This directory contains no wheel controller or wheel model.

## Indoor mapping and navigation

From the Robonix checkout, initialize the contract libraries and enter the robot directory. The [indoor guide](deploy/indoor/README.md) ([Chinese](deploy/indoor/README-zh.md)) lists the host packages for Ubuntu 22.04, Python 3.10 and ROS 2 Humble.

```bash
git submodule update --init capabilities/lib/{common_interfaces,rcl_interfaces,unique_identifier_msgs}
cd robots/unitree-go2
./go2 test
./go2 doctor --client
./go2 setup --client
./go2 demo --full --client
```

The demo runs in an isolated network namespace. It saves a partial map, restores a checkpoint, extends the map, updates a selected area and runs navigation. Check for `SIMULATION PASS` in the terminal. Under the printed directory, `navigation/client-events.jsonl` records the Client exchange and `routes/*/events.jsonl` records each route. Omit `--client` for the CLI demo, which writes `navigation/events.jsonl`. The [indoor guide](deploy/indoor/README.md#simulation-and-client) explains how to test voice input and find the preview.

Setup reads the checked-out Robonix sources, including `services/mapping`, `services/navigation` and the shared robot description. It applies the [indoor patches](deploy/indoor/patches/) only to a private copy under `GO2_INDOOR_HOME`. Use a separate data directory for each active checkout. The [source list](deploy/indoor/sources.json) pins the scan converter, SLAM Toolbox and optional Client. [Third-party notices](THIRD_PARTY.md) cover the model, SDK and patches.

## Other deployments

Use a separate shell for each deployment. Install the Robonix tools from the repository root with `make install` and register that checkout with `rbnx setup "$PWD"`. Select a manifest with `rbnx build -f`. Run the commands below from `robots/unitree-go2` with ROS 2 Humble, Cyclone DDS, Docker for Scene, the Robonix Python API and the required code generation tools.

| Profile       | Entry point                                        | Settings to review                                                                       |
| ------------- | -------------------------------------------------- | ---------------------------------------------------------------------------------------- |
| Default       | [robonix_manifest.yaml](robonix_manifest.yaml)     | Map ID, sensor source, network interface and [landmarks](config/semantic_landmarks.yaml) |
| Jetson        | [No motion](deploy/jetson-full-nomotion/README.md) | ARM64, Ethernet, local speech model                                                      |
| Sport actions | [Seven actions](deploy/sport-actions/README.md)    | One action service and seven skills with exclusive chassis access                        |

For the default deployment, provide the dedicated interface in `GO2_NETWORK_INTERFACE` and set `VLM_BASE_URL`, `VLM_MODEL` and `VLM_API_KEY` in the shell. Keep credentials outside the checkout. Set `GO2_FUNASR_MODEL_PATH` to the local model directory. The default mode loads `lab_go2` for localization. Set `GO2_MAP_ID` and `SEMANTIC_LANDMARKS_FILE` for your own map.

```bash
source /opt/ros/humble/setup.bash
source scripts/env.sh
bash build.sh
```

`build.sh` prepares the model and ROS messages, builds the motion state relay and runs `rbnx build -f robonix_manifest.yaml`. To reuse local Unitree sources, export `UNITREE_SDK2_DIR` and `UNITREE_ROS2_DIR` before sourcing the environment. Otherwise [unitree.sh](scripts/unitree.sh) fetches [SDK2 at 21d0a3b](https://github.com/unitreerobotics/unitree_sdk2/tree/21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b) and [unitree_ros2 at 668d1ec](https://github.com/unitreerobotics/unitree_ros2/tree/668d1ec5a05d1c38d3306bdca7d59f2ba3581a88) into `rbnx-build/deps`. The [model downloader](scripts/fetch_model.py) checks the SHA-256 of each mesh. Rebuild after changing the manifest or configuration.

## Hardware

Use the [supervised indoor workflow](deploy/indoor/README.md#mapping-on-hardware) for hardware sessions. Check the wired interface, sensor identity, timestamps, map and live pose before dispatching a route. Start with a stationary preview and keep the remote available for takeover and emergency stop. The default environment keeps navigation output on `/robonix/nomotion/cmd_vel`. The supervised indoor profile supplies the separate audited motion settings. Run only one controller at a time. End the active session before switching to sport actions.

## Offline checks

From this directory run `python3 -m unittest discover -s tests -p test_deployment.py` and `./go2 test`. [Action tests](skills/go2_sport_actions/README.md#offline-checks) exercise the separate runtime over loopback. The robot, maps, calibration data collected on site and generated binaries stay outside the test fixtures.

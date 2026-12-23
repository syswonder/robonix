# Go2 indoor mapping and multi-goal navigation

[Chinese guide and voice examples](README-zh.md)

Run the commands below from `robots/unitree-go2`. Start with a simulated room. Existing site maps, odometry conventions and poses belong to a specific robot and site.

## Prepare a host

Use Ubuntu 22.04, ROS 2 Humble Desktop, the system Python 3.10, Rust stable and uv. Register the Robonix source tree and initialize the three interface submodules as shown in the [robot guide](../../README.md). The mapping pose-graph tool needs SLAM Toolbox 2.6.10. This profile uses SLAM Toolbox for mapping and AMCL for localization. Its native build also checks for RTAB-Map.

On hosts with the ROS package source configured, install the missing dependencies from this list.

```bash
sudo apt install git build-essential cmake pkg-config libssl-dev protobuf-compiler \
  python3-colcon-common-extensions python3-yaml python3-numpy python3-pil \
  libceres-dev libeigen3-dev libsuitesparse-dev liblapack-dev libboost-serialization-dev \
  libboost-thread-dev libboost-filesystem-dev libboost-system-dev libtbb-dev qtbase5-dev \
  bubblewrap ros-humble-rmw-cyclonedds-cpp ros-humble-navigation2 ros-humble-nav2-bringup \
  ros-humble-slam-toolbox ros-humble-pointcloud-to-laserscan ros-humble-imu-filter-madgwick \
  ros-humble-rtabmap-ros ros-humble-tf2-sensor-msgs ros-humble-robot-state-publisher
```

```bash
./go2 test
./go2 doctor
./go2 setup
./go2 demo --full
```

The first doctor run can report missing build products. Setup reads the shared mapping, navigation, robot description and audio sources from this checkout and applies [patches](patches/) only to private copies. Check that `services/mapping` exists. Use `./go2 setup --sources DIR` with local mirrors matching [sources.json](sources.json). The build also needs the Unitree checkouts and Cargo and Python dependencies. Stop the active deployment before rebuilding. Keep one writable `GO2_INDOOR_HOME` per checkout, shared between terminals. It defaults to `~/.local/share/robonix/go2-indoor`.

## Simulation and Client

The isolated simulation generates room scans and runs the scan converter, mapper, global localization, planner and navigation service. The chassis is simulated. `--full` also tests automatic checkpoints, rollback, continuation from a different known pose and a local rescan. Look for `SIMULATION PASS`, then check the printed output directory.

| Demo             | Record                                                                     | Preview                                       |
| ---------------- | -------------------------------------------------------------------------- | --------------------------------------------- |
| CLI              | `navigation/events.jsonl`                                                  | `navigation/route.html`                       |
| Automated Client | `navigation/client-events.jsonl` and one `routes/*/events.jsonl` per route | `routes/*/route.html` for the preview request |

For Client use Python 3.11 or later and `libportaudio2`. Set `GO2_CLIENT_PYTHON` to the interpreter path if needed. Keep ROS on its system Python.

```bash
./go2 doctor --client
./go2 setup --client
./go2 demo --full --client
./go2 demo --interactive
```

The automated Client uses text by default. To replay recorded speech, set `GO2_DEMO_VOICE_DIR` to a folder with `single.wav`, `stations.wav` or `through.wav`. Use mono 16-bit PCM at 16 kHz. The demo uses text for missing samples. Check for `Voice test` and `ASR` in the terminal to confirm which recordings ran. The [sample phrases](README-zh.md#%E8%87%AA%E5%8A%A8%E9%AA%8C%E6%94%B6) must match the simulated room.

Open the loopback Client and map URLs printed by the interactive demo. Use `list` to see saved names. The [Mandarin examples](README-zh.md) cover a single destination, sequential stops, continuous waypoints, a preview, stop and cancellation. Both text and final speech transcripts use the same map-specific names. Press Ctrl+C to end the demo.

## Mapping on hardware

Review the [hardware requirements](../../README.md#hardware). Verify the physical sensor installation, wired interface, odometry, transforms, takeover and emergency stop. Inspect the traffic before selecting the mode and marker values for the particular firmware.

```bash
read -rp "Dedicated Go2 interface " GO2_NETWORK_INTERFACE
export GO2_NETWORK_INTERFACE
./go2 inspect
./go2 calibrate
read -rp "Verified modes " GO2_ALLOWED_MODES
read -rp "Verified state markers " GO2_ALLOWED_STATE_MARKERS
export GO2_ALLOWED_MODES GO2_ALLOWED_STATE_MARKERS
./go2 mapping
```

In the [mapping UI](http://127.0.0.1:8091), confirm continuous pose and scan updates. Use the handheld remote for mapping. Inspect walls on both sides of a turn, then save to a new map ID such as `floor1`. Stop the foreground deployment with Ctrl+C and wait for shutdown before switching modes.

| Task                      | Operation                                                                                                                                                                                                |
| ------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Recover a good checkpoint | Choose an automatic save from before the error. Return to a known area, verify localization and resume. Save the recovered map explicitly.                                                               |
| Extend a map              | Place the robot in a known area. Run `./go2 continue floor1` and verify the estimated position and heading before surveying new space.                                                                   |
| Rescan part of a map      | Select **Maps → Local rebuild**, close the polygon and prepare it. Localize outside the polygon in retained free space. Enter the region to rescan and save a new map. Keep the remaining map connected. |

## Save places and preview

In terminal A run `./go2 navigation floor1` with motion disabled. Verify the pose against the walls, especially in similar corridors. In terminal B use the same source tree, home directory and interface. Run `./go2 status`. Stop at each destination before marking it. For example, use `./go2 mark floor1 entrance` at the entrance. Mark `corner` and `room` at their own locations. You can also supply `X Y YAW` in metres and radians.

```bash
./go2 list floor1
./go2 plan floor1 entrance corner room
./go2 plan floor1 entrance corner room --through
```

A preview calls the planner without issuing a motion goal. The first route stops at every destination. The second treats intermediate points as waypoints. Paths may change during execution.

## Supervised execution

A trained operator must be present with manual takeover and emergency stop available. Check the robot is standing, disconnected from the charger and has clearance for the selected route. Test one nearby goal and inspect the stop before a longer route. Follow the [operator procedure](README-zh.md) for the verified session settings. Keep motion acknowledgements out of startup files.

Stop the preview session before starting `./go2 navigation floor1 --supervised` in terminal A. Use `--execute` on the selected plan in terminal B only after the operator has checked the preview. To use Client, include `--client` on the navigation command and follow the Client instructions in the operator procedure. In a supervised session a Client request can initiate motion. Use only one dispatcher. Type `stop` and press Enter or use Ctrl+C to end a terminal route. Check that the robot actually stops.

### Classic gait

Firmware markers vary. On the supported profile, an acknowledgement of the classic gait request alone cannot establish that the robot has switched. Inspect `classic_ready` for the observed 2010 marker. The dispatcher withholds the goal if it fails to confirm the switch. `classic_unconfirmed` after arrival means the return to classic gait remains unverified. Set `GO2_INDOOR_CLASSIC_WALK=manual` before starting the session to retain manual selection. Retest switching, arrival and cancellation on each robot.

## Inspect an outcome

`./go2 versions` reports source revisions. `./go2 status` shows live mapping or localization state. Check `routes/*/events.jsonl` for `route_complete` after execution. `preview_complete` indicates planning only. A terminal interrupt exits with 130. Inspect the logs for other nonzero exits and check the physical stop before issuing another goal.

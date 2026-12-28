# Unitree Go2 MuJoCo

Four simulator primitives provide chassis, LiDAR, IMU and front RGB-D. Named actions and calibrated floor transitions remain local skills. Mapping, navigation and exploration use monorepo packages. Sensor code was compared with Ranger MuJoCo. Go2 preserves sensor-header timestamps, validates all RGB-D inputs during activation and supports floor-transition camera transforms. Ranger supports separate front and wrist cameras, optional depth and stream advertisement. Their topic and lifecycle differences remain deployment-owned.

## Source and dependencies

Migrated from https://github.com/syswonder/robot-unitree-go2-mujoco at `6b6fd9af5f3e6293ff15eb5ca61b4df3730199d3`. Uses services/mapping (#481), services/navigation (#422) and skills/explore (#423), all available in dev.

## Exploration behavior

The shared Explore skill reads the robot footprint from Soma and uses its inscribed radius plus 0.05 m: 0.25 m for this deployment's 0.70 by 0.40 m rectangle. If Soma is unavailable, the shared skill falls back to its own 0.22 m default. This differs from the previous deployment-local 0.403 m circumscribed radius; navigation still uses the declared footprint and its costmap. The old robot_radius_m, approach_distance_m, failed_goal_radius_m and failed_goal_ttl_s options are not supported by shared Explore and are omitted. Set timeout_s in each exploration request. Validate narrow passages and failed-goal recovery during ROS/Atlas acceptance.

## Runtime assets

Mesh binaries, scenes, maps and model weights are hosted in Robonix Hub. [assets.lock.json](assets.lock.json) records immutable versioned URLs, SHA-256 values and the installed paths. Run `python3 scripts/fetch-assets.py` before building. The installer verifies both cached and downloaded archives and restores the original runtime layout. Hub uploads require approval before their public URLs become available. Set ROBONIX_ASSETS_CACHE to share the verified download cache.

## Build and run

Run these commands from `robots/unitree-go2/deploy/mujoco`. Install Docker, ROS 2 Humble runtime images, uv, Node.js 20+ for simulation and a current Robonix CLI. Before running the commands below, copy `.env.example` to `.env`, set `ROBONIX_SOURCE_PATH` to this checkout and configure `VLM_API_KEY`; bootstrap loads this file and requires the key.

```bash
export ROBONIX_SOURCE_PATH="$(git rev-parse --show-toplevel)"
python3 scripts/fetch-assets.py
bash scripts/bootstrap.sh
bash sim/start.sh --backend native --headless
# In a second terminal, load the same environment
source scripts/env.sh
rbnx boot --no-update-check
```

Native camera rendering requires OpenGL. Web mode uses Playwright Chromium. Configure only one backend per ROS domain and bridge port. Calibration and deployment configuration remain local to this robot. Read the source-specific guides and capability descriptions before commanding motion. Hardware and full integration validation are scheduled after merge as required by the migration plan.

![Unitree Go2 MuJoCo](assets/robot.jpg)

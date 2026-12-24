# Unitree Go2 MuJoCo

Four simulator primitives provide chassis, LiDAR, IMU and front RGB-D. Named actions and calibrated floor transitions remain local skills. Navigation and exploration use monorepo packages. Mapping points to its planned monorepo directory and must migrate before this deployment is merged. Sensor code was compared with Ranger MuJoCo. Go2 preserves sensor-header timestamps, validates all RGB-D inputs during activation and supports floor-transition camera transforms. Ranger supports separate front and wrist cameras, optional depth and stream advertisement. Their topic and lifecycle differences remain deployment-owned.

## Source and dependencies

Migrated from https://github.com/syswonder/robot-unitree-go2-mujoco at `6b6fd9af5f3e6293ff15eb5ca61b4df3730199d3`. Uses services/navigation (#422) and skills/explore (#423). Also requires services/mapping from the service-map-rbnx migration (sheet row 47); that target directory is not present in the current dev branch.

## Runtime assets

Mesh binaries, scenes, maps and model weights are hosted in Robonix Hub. [assets.lock.json](assets.lock.json) records immutable versioned URLs, SHA-256 values and the installed paths. Run `python3 scripts/fetch-assets.py` before building. The installer verifies both cached and downloaded archives and restores the original runtime layout. Hub uploads require approval before their public URLs become available. Set ROBONIX_ASSETS_CACHE to share the verified download cache.

## Build and run

Run these commands from `robots/unitree-go2/deploy/mujoco`. Install Docker, ROS 2 Humble runtime images, uv, Node.js 20+ for simulation and a current Robonix CLI.

```bash
export ROBONIX_SOURCE_PATH="$(git rev-parse --show-toplevel)"
python3 scripts/fetch-assets.py
bash scripts/bootstrap.sh
bash sim/start.sh --backend native --headless
# In a second terminal, configure VLM credentials then run
source scripts/env.sh
rbnx boot --no-update-check
```

Native camera rendering requires OpenGL. Web mode uses Playwright Chromium. Configure only one backend per ROS domain and bridge port. Calibration and deployment configuration remain local to this robot. Read the source-specific guides and capability descriptions before commanding motion. Hardware and full integration validation are scheduled after merge as required by the migration plan.

![Unitree Go2 MuJoCo](assets/robot.jpg)

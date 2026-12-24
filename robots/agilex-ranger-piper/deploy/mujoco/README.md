# Ranger + Piper MuJoCo

Six simulator primitives provide chassis, LiDAR, IMU, front RGB-D, wrist RGB-D and Piper arm feedback. The local pick skill remains simulator-specific. Navigation and exploration use monorepo packages. Mapping points to its planned monorepo directory and must migrate before this deployment is merged. The real Ranger deployment uses CAN devices and hardware drivers. This deployment instead uses MuJoCo physics, simulated odometry and sensors, the WebSocket bridge, and its own camera/arm calibration.

## Source and dependencies

Migrated from https://github.com/syswonder/robot-agilex-ranger_with_piper_mujoco at `362c9be37576ca69c1018c087d99f004d881f78d`. Uses services/navigation (#422) and skills/explore (#423). Also requires services/mapping from the service-map-rbnx migration (sheet row 47); that target directory is not present in the current dev branch.

## Runtime assets

Mesh binaries, scenes, maps and model weights are hosted in Robonix Hub. [assets.lock.json](assets.lock.json) records immutable versioned URLs, SHA-256 values and the installed paths. Run `python3 scripts/fetch-assets.py` before building. The installer verifies both cached and downloaded archives and restores the original runtime layout. Hub uploads require approval before their public URLs become available. Set ROBONIX_ASSETS_CACHE to share the verified download cache.

## Build and run

Run these commands from `robots/agilex-ranger-piper/deploy/mujoco`. Install Docker, ROS 2 Humble runtime images, uv, Node.js 20+ for simulation and a current Robonix CLI.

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

![Ranger + Piper MuJoCo](assets/robot.jpg)

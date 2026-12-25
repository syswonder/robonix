# Go2 on Jetson without motion

Use this profile with an ARM64 ROS 2 Humble environment. The manifest sets both chassis motion and operator presence to false, routes navigation to `/robonix/nomotion/cmd_vel` and reads the robot on `eth0`. Review the two interface settings and the [sensor configuration](../../config/go2_topics.yaml) for the target hardware.

Prepare the [default build prerequisites](../../README.md#other-deployments) and export `GO2_FUNASR_MODEL_PATH`, `VLM_BASE_URL`, `VLM_MODEL` and `VLM_API_KEY` outside the checkout. From `robots/unitree-go2` use the same SDK sources, verified meshes and Humble message overlay as the default profile.

```bash
source /opt/ros/humble/setup.bash
export GO2_NETWORK_INTERFACE=eth0
source scripts/env.sh
bash build.sh -f deploy/jetson-full-nomotion/robonix_manifest.yaml
source "$UNITREE_ROS2_SETUP"
```

`build.sh` fetches the verified meshes and external SDK checkouts, prepares the Humble message overlay and invokes `rbnx build -f`. Match `GO2_NETWORK_INTERFACE` to both interface entries if the hardware differs.

On the target, use the same `-f` argument with `rbnx boot` and `rbnx shutdown`. Check the provider paths in `deploy/jetson-full-nomotion/rbnx-boot/deployment.lock` and confirm the no-motion topic before evaluating the data streams.

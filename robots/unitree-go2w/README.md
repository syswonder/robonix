# Unitree Go2-W

![Unitree Go2-W](assets/robot.jpg)

The [default deployment](robonix_manifest.yaml) runs on the wheeled Go2-W with an Orin NX, Ubuntu 20.04 and ROS 2 Foxy. The [native manifest](deploy/native/robonix_manifest.yaml) links to that same file. It uses the Go2-W sensor and chassis primitives, the shared audio bridge and two robot-specific services for visual actions and speech. The chassis starts with `allow_motion: false`. The [visual action service](services/go2w_visual_action/README.md) has `motion_enabled: true` and can request repeated bounded forward steps in `run_step` after explicit chassis enable.

## Prepare the target

Install Robonix from the repository root and register the source tree. Use separate external checkouts of the Unitree SDK and ROS messages. These commands assume the checkout directories do not yet exist.

```bash
git submodule update --init capabilities/lib/{common_interfaces,rcl_interfaces,unique_identifier_msgs}
make install
rbnx setup "$PWD"
cd robots/unitree-go2w
export UNITREE_SDK2_DIR="$HOME/src/unitree_sdk2"
export UNITREE_ROS2_DIR="$HOME/src/unitree_ros2"
git clone https://github.com/unitreerobotics/unitree_sdk2.git "$UNITREE_SDK2_DIR"
git -C "$UNITREE_SDK2_DIR" checkout --detach 21d0a3b2c46ee48c8fdf2783becb6be3beb0a59b
git clone https://github.com/unitreerobotics/unitree_ros2.git "$UNITREE_ROS2_DIR"
git -C "$UNITREE_ROS2_DIR" checkout --detach 668d1ec5a05d1c38d3306bdca7d59f2ba3581a88
```

Provide CMake, GCC, colcon, libjpeg, uv, Cyclone DDS and the Foxy system Python. Set `CYCLONEDDS_SETUP` if its overlay is outside `$HOME/cyclonedds_ws/install/setup.bash`. Set `GO2_SDK_PYTHON` to a Python 3.11 interpreter with `robonix_api`, `grpcio-tools`, NumPy and PyYAML. Keep the system Python for Foxy. The optional user file `~/.config/robonix/env` supplies `VLM_BASE_URL`, `VLM_API_KEY` and `VLM_MODEL`. Keep that file private. Set `GO2W_JEV_MODEL_URL` in the launch shell for the visual action service. The optional VLM router uses loopback endpoints. If the external proxy requires authentication, configure `ROBONIX_VLM_ROUTER_UPSTREAM_TOKEN` for the router process only. The router never forwards Pilot credentials or this token to the local model.

## Build and check

```bash
bash deploy/native/validate.sh
bash build.sh
bash deploy/native/build-motion.sh
source deploy/native/env.sh
rbnx build -f deploy/native/robonix_manifest.yaml
```

The host build uses the shared `services/speech` and `primitives/audio/client_bridge` in this checkout. It downloads the speech models, the Foxy message helper and the [pinned wheel model](deploy/native/deps.lock). The model builder checks file hashes and all four continuous wheel joints. Build products and the Soma description live in `rbnx-build/`. `build-motion.sh` compiles and tests the chassis adapter and SDK daemon without authorizing motion.

## Run under supervision

Compare the network settings in [Cyclone DDS](deploy/native/cyclonedds.xml), the [sensor configuration](deploy/native/config.yaml) and the manifest with the target. This profile expects `eth10`. Check the LiDAR ground plane, camera frame, source topics and chassis address on each unit. Verify manual takeover and emergency stop before any hardware test.

Use `bash start.sh` in the foreground on the robot and `bash stop.sh` in a second shell to end the same deployment. Inspect `deploy/native/rbnx-boot/deployment.lock` and the boot logs. Confirm the providers are `go2w_native` and `go2w_chassis_motion`. Check telemetry and the disabled chassis before any explicit enable request. See [chassis controls](primitives/go2w_chassis_motion/README.md) for foreground and optional user service modes. Visual actions retain the 256 most recent task records in memory. Keep only one chassis controller active.

The [sport action](deploy/sport-actions/README.md) and [Jetson](deploy/jetson-full-nomotion/README.md) directories document quadruped-only configurations excluded from this deployment.

With motion disabled and the reverse audio bridge idle, run `"$GO2_SDK_PYTHON" deploy/native/verify_voice.py` from this directory. The interpreter needs the [Robonix Client](https://github.com/syswonder/robonix-client) package on its import path. The check sends synthesized speech through a loopback device, checks the transcript and compares the returned PCM bytes. It leaves the physical microphone and speaker unused.

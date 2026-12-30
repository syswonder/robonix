# Yobotics Y20W

The Y20W deployment combines an LCM chassis, Livox MID-360, SuperLIO and ybt_nav with the shared RealSense D435i, ALSA and speech packages. The two vision services consume the RGB stream from the `realsense_camera` instance. The route service and its skill communicate over a local Unix socket.

The target is a Linux robot with these devices. Hardware acceptance of this migration is pending. Build from the full checkout so the local packages can use the scripts in this deployment.

## ROS 2 workspaces

Use ROS 2 Humble. The deployment starts the Livox driver through `ros2_robot_stack`. The local `mid360_lidar` primitive registers the existing point cloud. Run only one driver for the sensor.

For a clean Livox workspace, use the [Robonix MID-360 build instructions](../../primitives/lidar/livox_mid360/README.md) to install Livox-SDK2 v1.2.5. The [driver build script](../../primitives/lidar/livox_mid360/scripts/build.sh) fetches [livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2) at `6b9356cadf77084619ba406e6a0eb41163b08039` and applies the Robonix patch. This is the main repository's reference revision. Verify its topics and message types against the Y20W SuperLIO input before using it. The original robot's driver revision is unconfirmed.

```bash
source /opt/ros/humble/setup.bash
driver=$(realpath ../../primitives/lidar/livox_mid360)
rbnx build -p "$driver"
export Y20W_LIVOX_SETUP="$driver/rbnx-build/ws/install/setup.bash"
source "$Y20W_LIVOX_SETUP"
ros2 launch livox_ros_driver2 msg_MID360_launch.py --show-args
```

Request the Y20W robot's matching SuperLIO and navigation workspaces from the [Y20W maintainers](#maintainers). Ask for the source archives or repository URLs and commit IDs, the dependency list, and the matching map and configuration. The migration snapshot contains no revision pins for these two workspaces. Check the installed versions against the robot's release before rebuilding.

Use the `super_lio` package with `relocation.launch.py` and `Livox_mid360.launch.py`. The navigation workspace must provide `ybt_nav` with `nav.launch.py` and `goal.py`. For source installs, put each supplied checkout in its workspace's `src/` directory. In a fresh shell with the Livox overlay sourced, install the release-specific dependencies and build in order.

```bash
cd "$LIO_WS"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install
export Y20W_LIO_SETUP="$PWD/install/setup.bash"
source "$Y20W_LIO_SETUP"
ros2 launch super_lio relocation.launch.py --show-args

cd "$NAV_WS"
rosdep install --from-paths src --ignore-src -r -y
colcon build --symlink-install --install-base install_ros2
export Y20W_NAV_SETUP="$PWD/install_ros2/setup.bash"
source "$Y20W_NAV_SETUP"
ros2 launch ybt_nav nav.launch.py --show-args
ros2 pkg executables ybt_nav
```

Set `LIO_WS` and `NAV_WS` to the absolute workspace roots before running these commands. For prebuilt overlays, use the supplied `setup.bash` files in the same order. Verify the sensor configuration, map and frames on the target robot.

## Build and check the deployment

Use Linux with ROS 2 Humble, Python 3.10+, venv, pip, OpenCV, cv_bridge and a matching Robonix 1.2 checkout. Install the Robonix tools there with `make install` and point `rbnx setup` at that checkout. Run the following from the directory containing `robonix_manifest.yaml`.

```bash
source /opt/ros/humble/setup.bash
export ROBONIX_DEPLOY_DIR="$PWD"
export Y20W_LIVOX_SETUP=/path/to/livox_ws/install/setup.bash
export Y20W_LIO_SETUP=/path/to/superlio/install/setup.bash
export Y20W_NAV_SETUP=/path/to/nav/install_ros2/setup.bash
export SPEECH_BACKEND=tencent
rbnx build -f robonix_manifest.yaml
```

Replace the setup paths with the installed ROS workspaces. Only enabled processes require their corresponding setup files. Supply `VLM_API_KEY` for Pilot. `scene_understanding` uses `DASHSCOPE_API_KEY` when set and falls back to `VLM_API_KEY`. For Tencent speech, set `TENCENT_ASR_APPID`, `TENCENTCLOUD_SECRET_ID` and `TENCENTCLOUD_SECRET_KEY` outside Git. Check the ALSA input and output names on the target machine.

The manifest uses the shared [speech service](../../services/speech/) in place of the original `speech_asr` package so the robot can use the main repository's ASR, wake-word and TTS implementation. The deployment keeps the Tencent backend, the original wake phrase and thresholds, and `audio_driver` for playback. The vision service requires an HTTPS endpoint and rejects redirects.

The manifest starts with `dry_run: true` for LCM, `start_navigation: false` for the ROS stack and `enabled: false` for both the route service and its skill. These switches are independent. Keep navigation disabled until the lidar transform and controlled stops have been verified. External ROS programs and manual LCM tools can bypass the chassis primitive.

The ROS stack starts one Livox driver. The lidar primitive registers the existing `/cloud_positive` point cloud. Check its publisher, timestamps, IMU and TF, then measure the `base_link` to `livox_frame` transform in the URDF before localization. Review goals and automatic charging settings before enabling navigation.

For `chassis_control`, state 0 selects planar velocity. The default duration is 0.5 seconds, with a limit of 2 seconds. Zero velocity stops motion. Distance and angle shortcuts are unsupported. States 1, 2 and 3 select the Y20W presets `crouch`, `stand` and `dance` through `quadruped/posture` and require zero velocity. Success indicates dispatch or a dry run, without confirmation of physical motion.

Install PyYAML and run the hardware-free checks from the deployment directory.

```bash
python3 -m unittest discover -s tests
python3 -m unittest discover -s primitives/ros2_robot_stack/tests
python3 -m unittest discover -s services/scene_understanding/tests
```

The live process group test requires Linux. Test the camera, audio, navigation and controlled stops on the intended hardware before deployment.

## Maintainers

- [chenx1118](https://github.com/chenx1118)
- [Hourse-xing](https://github.com/Hourse-xing)

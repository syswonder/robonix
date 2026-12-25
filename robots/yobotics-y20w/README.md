# Yobotics Y20W

The Y20W deployment combines an LCM chassis, Livox MID-360, SuperLIO and ybt_nav with the shared RealSense D435i, ALSA and speech packages. The two vision services consume the RGB stream from the `realsense_camera` instance. Route navigation and its skill exchange requests over a local Unix socket.

The target is a Linux robot with these devices. Hardware acceptance of this migration is pending. Build from the full checkout so the local packages can use the scripts in this deployment.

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

The manifest starts with `dry_run: true` for LCM, `start_navigation: false` for the ROS stack and `enabled: false` for both the route service and its skill. These switches are independent. Keep physical outputs isolated during initial checks. External ROS programs and manual LCM tools can bypass the chassis primitive.

The ROS stack starts one Livox driver. The lidar primitive registers the existing `/cloud_positive` point cloud. Check its publisher, timestamps, IMU and TF, then measure the `base_link` to `livox_frame` transform in the URDF before localization. Review goals and automatic charging settings before enabling navigation.

For `chassis_control`, state 0 selects planar velocity. The default duration is 0.5 seconds, with a limit of 2 seconds. Zero velocity stops motion. Distance and angle shortcuts are unsupported. States 1, 2 and 3 select the Y20W presets `crouch`, `stand` and `dance` through `quadruped/posture` and require zero velocity. Success indicates dispatch or a dry run, without confirmation of physical motion.

Install PyYAML and run `python3 -m unittest discover -s tests` for the hardware-free checks. Test the camera, audio, navigation and controlled stops on the intended hardware before deployment.

## Maintainers

- [chenx1118](https://github.com/chenx1118)
- [Hourse-xing](https://github.com/Hourse-xing)

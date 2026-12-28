# Wheeltec R550 chassis

This package wraps the ROS 2 Humble `turn_on_wheeltec_robot` base serial and EKF launches. Source the vendor workspace before boot. Install `tf2_ros`, `joint_state_publisher`, `imu_filter_madgwick` and `robot_localization`. The vendor driver owns the serial port. The deployment supplies the URDF. Set `imu_filter_config` to a YAML file to override the Madgwick defaults.

Run `rbnx validate .` and `bash scripts/build.sh` from this directory. Use the same Python environment for build and runtime. Set `R550_PYTHON` to select its interpreter.

Configure the topics in `config.spec` to match the vendor launch files. The defaults expect reliable feedback on `/imu/data` and `/odom_combined` and a Twist subscriber on `/cmd_vel`. The bridge publishes static transforms from `base_footprint` to `base_link` and `gyro_link`. Check for duplicate transforms before boot.

The move RPC uses open-loop timing at 0.3 m/s or 0.6 rad/s for distance or angle commands. Velocity commands default to one second and clamp to 0.5 m/s and 1 rad/s. Commands over 15 seconds are rejected. Stop other velocity publishers before using the RPC. It cannot arbitrate with Nav2 or verify distance traveled. Verify the base command watchdog and emergency stop before motion tests.

Run `python -m unittest discover -s tests` offline. After deployment, check stationary odometry and IMU orientation first. With the tracks lifted and the emergency stop in reach, check command direction and confirm that cancellation stops the tracks.

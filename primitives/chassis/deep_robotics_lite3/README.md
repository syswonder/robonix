# Deep Robotics Lite3 chassis

This primitive provides odometry, velocity control, posture requests, and health telemetry for a Lite3 motion host or an external ROS 2 simulator.

## Dependencies

Use Linux, ROS 2 Humble, and the Python interpreter that can import both rclpy and the Robonix Python API. Install the API from your Robonix checkout with `python3 -m pip install "$ROBONIX_SOURCE_PATH/pylib/robonix-api"` in a virtual environment with system site packages. Source the ROS setup first. The launcher reads `RBNX_ROS_SETUP` or uses `/opt/ros/$ROS_DISTRO/setup.bash` with Humble as the default.

Install the ROS packages for geometry_msgs, nav_msgs, sensor_msgs, std_msgs, tf2_msgs, rosgraph_msgs, std_srvs and ros2cli. Use the same RMW and ROS domain as the other providers. Simulation uses the ros2 topic command for discovery.

The hardware backend implements the [Lite3 ROS motion protocol](https://github.com/DeepRoboticsLab/Lite3_ROS/tree/e4ab5dc1c7f3ff46274162a1ef302253936578aa) in Python. The default hardware setting is `state_frame_bytes: 212` without a policy field. Set `state_frame_bytes: 220` only for the native-aligned layout with `robot_policy_state`. Confirm the firmware layout and the type-1 state header before deployment. The driver rejects packets with a mismatched size or type. No vendor SDK, shared library or separate transfer process is required. See [protocol attribution](https://github.com/DeepRoboticsLab/Lite3_ROS/tree/e4ab5dc1c7f3ff46274162a1ef302253936578aa).

## Build and test

Set `ROBONIX_SOURCE_PATH` to the Robonix checkout and configure rbnx for it. From the package directory, run the following offline checks.

```bash
rbnx build -p "$PWD" --clean --no-update-check
PYTHONPATH="$PWD/rbnx-build/codegen/robonix_mcp_types:$PWD/rbnx-build/codegen/proto_gen:$(rbnx path robonix-api):${PYTHONPATH:-}" python3 -B -m unittest discover -s tests
bash tests/test_scripts.sh
```

## Simulation

Use a separate ROS network and a running bridge that publishes advancing `/clock`, `/odom`, and `/joint_states`, consumes `/cmd_vel`, and provides the Trigger services in [CAPABILITY.md](CAPABILITY.md). The bridge owns the simulated odometry frames and TF. The provider checks odometry stamps for resets and stalls when `use_sim_time` is enabled. Motion deadlines and the feedback watchdog use monotonic time.

```yaml
primitive:
  - name: lite3_quadruped
    path: ${ROBONIX_SOURCE_PATH}/primitives/chassis/deep_robotics_lite3
    config:
      backend: simulation
      use_sim_time: true
      odom_topic: /odom
      twist_in_topic: /cmd_vel
```

Build the deployment with `rbnx build -f <manifest>` and start it with `rbnx boot -f <manifest>` in the isolated simulation environment. For an existing container, set `LITE3_SIM_CONTAINER` and mount the package including its generated bindings and the Robonix API at their host paths. Without that variable the provider runs locally. Explicit backend selectors in the manifest, `LITE3_BACKEND` and `ROBONIX_LITE3_MODE` must agree.

## Hardware

Set `backend: hardware` and supply the motion host's IPv4 address as `target_ip` in the deployment. The default backend is hardware and initialization refuses a missing address. Review [config.spec](config.spec) for port and frame settings. The deprecated `app_port` setting is accepted but the driver never opens the mobile app port.

Activation binds the feedback socket, waits for a matching state frame, starts the 200 ms heartbeat and requests navigation mode (`init`). Deactivation cancels bounded motion, requests zero velocity, and closes the backend. Reactivation repeats the mode request. The hardware backend consumes one velocity topic. It does not expose generic raw UDP command topics, an app relay or a custom status topic. Use a controlled test area and a verified independent stop mechanism. This provider has no hardware emergency-stop RPC.

Hardware `stand` and `sit` share a toggle. A matching request returns `already` without sending. Otherwise a successful dispatch returns `dispatched` after one second. Verify the physical result before sending another request. Avoid automatic retries.

Only stationary standing permits a `sit` toggle. A `stand` request can send a toggle from unknown idle feedback. Verify the physical pose before requesting it, because an undocumented state can represent an unexpected posture. See [posture guards](CAPABILITY.md#posture). Keep control exclusive and supervise startup.

The chassis publishes `odom → base_link` when `publish_odom_tf` is true. Disable it if a different component owns that transform. Mapping owns `map → odom`. Set `odom_rate_hz` to cap hardware odometry publication. Incoming packets determine the maximum available rate. The driver also publishes `/leg_odom`, `/imu/data`, `/joint_states`, `/handle_state` and `/us_publisher/ultrasound_distance`.

To include sensor availability in the Soma snapshot, map each torso component name in `health_topics` to a ROS `topic` and a `type` of `PointCloud2`, `Imu`, or `CameraInfo`. Optional `audio_bridge_port` and `audio_card` enable local client and robot audio probes.

## License

The package retains Apache-2.0 for the imported provider. New files carrying MulanPSL-2.0 use the Robonix license. The vendor protocol reference carries the [DeepRoboticsLab MIT notice](https://github.com/DeepRoboticsLab/Lite3_ROS/tree/e4ab5dc1c7f3ff46274162a1ef302253936578aa).

## Pilot posture control

Use `lite3_quadruped.quadruped_posture` with `posture_name` set to `stand` or `sit` only. Call once and inspect the result. Do not retry a failed or unconfirmed toggle. On hardware the MCP handler waits up to 15 seconds after dispatch for fresh stationary feedback matching the target for 0.5 seconds. A simulation response indicates bridge acceptance. The gRPC endpoint retains its dispatch response. No movement or mode-switching tool is exposed to Pilot.

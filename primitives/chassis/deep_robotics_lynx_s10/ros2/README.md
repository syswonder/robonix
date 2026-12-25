# Lynx S10 chassis primitive

Robonix primitive for the DeepRobotics Lynx S10 chassis. It receives generic velocity and gait requests and converts them into the Lynx ROS 2 (`drdds`) messages. It does not plan routes, stand the robot automatically, switch control posture, or use the robot's `/ODOM`.

| Interface                                   | Purpose                                                                                                                                         |
| ------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- |
| `robonix/primitive/chassis/twist_in`        | `/cmd_vel`; generic velocity input                                                                                                              |
| `robonix/primitive/chassis/gait_in`         | v2: `/outdoor/gait_name`, String `flat` or `stairs`; only declared when output is allowed                                                       |
| `robonix/primitive/chassis/status`          | `/outdoor/chassis_state`: measured gait, supported list, switch and motion permissions, feedback age and blocking reasons                       |
| `robonix/primitive/chassis/diagnostics`     | `/outdoor/chassis_diagnostics`: fault snapshot from `/fault_aggregator`; 0x8014 maps to `joint_position_limit`, unknown codes keep their source |
| `set_mode`, `set_gait`, `quadruped/posture` | gRPC requests for the local operator only; wait for device confirmation                                                                         |
| `/MOTION_INFO`                              | Actual state forwarded from the robot communication domain; for internal conversion only                                                        |

`allow_motion` and `allow_gait` in `config` both default to false; inspection-only init does not create real velocity or gait publishers. `robot_domain_id` defaults to 0 and must differ from the service `ROS_DOMAIN_ID`. Set `config.robot_ip` to the chassis IPv4 address. INIT rejects a missing or invalid address. `robot_port` defaults to 30004. For the standalone preparation CLI, set `LYNX_ROBOT_IP` and optionally `LYNX_ROBOT_PORT`. `run_dir` stores logs from the two bridge processes.

Velocity conversion and robot forwarding use two separate processes: if the former fails, the latter still sends zero velocity after a 0.35 s timeout. Commands are passed only when actual feedback is at state=17 with a navigation gait and usage_mode=1. Both bridge levels read `max_speed_mps` and `max_angular_speed_rps` from the chassis config, both defaulting to 0.4 (m/s, rad/s) when unset. Reverse motion and lateral motion are forbidden. Gaits are limited to 0x3002 and 0x3003; the navigation service stops the robot and waits for feedback when switching gait.

INIT only validates configuration and declares interfaces; ACTIVATE starts the bridges, and DEACTIVATE and SHUTDOWN close them. Child processes are managed through the Robonix SDK; if either bridge exits, the whole primitive stops and sends zero velocity. A device lock prevents a second copy of this primitive from starting in the same robot communication domain for the same user.

`allow_manual` defaults to false. Enable manual operation only with explicit authorization, with motion enabled and gRPC bound to the loopback address; gait also requires `allow_gait`. Manual operation is forbidden during navigation and calibration. The Lynx deployment keeps a compatibility entry point at `robots/deep-robotics-lynx-s10/deploy/outdoor/scripts/prepare_chassis.py`; Scene does not run it. The fault snapshot is diagnostic only; missing messages do not mean there is no fault. Stop and speed protections are unchanged.

## Dependencies and build

The machine needs ROS 2 Humble and the prebuilt `drdds` message package at `$HOME/drdds_build_ws/install`; set `DRDDS_SETUP` to use another prefix. `scripts/build.sh` runs `rbnx codegen` and writes `rbnx-build/.rbnx-built`; `scripts/start.sh` sources ROS and drdds and starts `python3 -m lynx_chassis.main`.

```bash
source /opt/ros/humble/setup.bash
source "$HOME/drdds_build_ws/install/setup.bash"
bash scripts/build.sh
bash scripts/start.sh
```

Set `LYNX_PYTHON` to select the interpreter. In deployments the primitive is normally started by `rbnx boot`; a device lock rejects a second instance in the same robot communication domain.

## Tests

Run the offline tests from the primitive directory:

```bash
PYTHONPATH=. python3 -m pytest tests/
```

`test_gait_dds.py` needs ROS and drdds and uses only the isolated local domains 229/230. The Chinese version of this README is kept in `README-zh.md`.

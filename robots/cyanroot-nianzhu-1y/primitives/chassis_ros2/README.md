# Slamware chassis primitive (ROS 2 node backend)

A [Robonix](https://github.com/syswonder/robonix) primitive package for Slamtec Slamware mobile bases, driven through the vendor ROS 2 SDK node. It implements only standard Robonix contracts, so any Robonix deployment can drive the base, read its sensors, and use its built-in navigation and maps.

A sibling package provides the same contracts through the vendor C++ SDK. Both follow one behavior specification (`spec/BEHAVIOR.md`) and pass one conformance suite (`tests/conformance/`); those files are identical in both packages.

## Contracts

| Area       | Contracts                                                                                                                                        |
| ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------ |
| Chassis    | `move` (gRPC and MCP), `odom`, `twist_in`                                                                                                        |
| Sensors    | `lidar/lidar`, `imu/imu`, `health/state`, `health/stream`                                                                                        |
| Navigation | `navigate`, `navigate/status`, `navigate/cancel`, `set_speed_limit`, `get_speed_limit`, `adjust_speed`                                           |
| Map        | `pose`, `occupancy_grid`, `save_map`, `load_map`, `list_maps`, `delete_map`, `switch_mode`, `get_mode`, `get_pose`, `pose_estimate`, `reset_map` |

No lifecycle Driver is declared; Robonix supplies the shared lifecycle.

## Coverage

| Backend                                 | System                              | Status                                                                                                    |
| --------------------------------------- | ----------------------------------- | --------------------------------------------------------------------------------------------------------- |
| Vendor ROS 2 SDK node (`backend: ros2`) | Ubuntu 22.04, aarch64, ROS 2 Humble | built, started with `rbnx boot` against a fake vendor node, all contracts ACTIVE; not yet run on a device |
| Fake chassis (`backend: fake`)          | any                                 | conformance suite passes                                                                                  |

## Safety defaults

Speed, distance, duration and timeout limits (spec section 4, rows marked *safety*) are conservative starting points, not values validated on your robot. Review them before the first run on real hardware. Lowering them is always allowed; raising them is at your own risk.

## Vendor SDK and node

The vendor SDK and ROS 2 node are not part of this repository. Obtain them from the vendor and follow the vendor's license terms. Run the vendor node yourself; this package talks to it over its default topics and services (names configurable, see `vendor_*` keys).

`scripts/build.sh` needs the vendor's `slamware_ros_sdk` message types. When a vendor workspace is not sourced, it generates them from the SDK archive or directory given in `SLAMWARE_ROS2_SDK` (definitions only; nothing from the SDK is stored in this repository).

What the vendor node does not report, and how this package handles it:

- **Navigation speed ceiling**: not reported, so `nav_max_linear_mps` must be set in the deployment configuration; without it navigation is refused.
- **E-stop**: not reported; the e-stop rules of the specification never trigger with this backend. Rely on the hardware e-stop.
- **End of a navigation run**: not reported. A run succeeds when the map pose is within `nav_goal_tolerance_m` and `nav_goal_yaw_tolerance_deg` of the goal and the base stays still (`nav_still_*`) for `nav_settle_sec`; it fails, and is cancelled on the device, when the base stays still away from the goal for `nav_stall_sec`.

## Build and run

```bash
bash scripts/build.sh      # venv, robonix-api, rbnx codegen (needs ROS 2 Humble)
bash scripts/start.sh      # normally started by `rbnx boot`
```

Configuration keys and defaults: spec section 4, plus this package's keys in `slamware_ros2_chassis/config.py` (`backend` `fake` or `ros2`, map directory, topic prefix and periods, vendor endpoint names, navigation-end judgement).

## Tests and self-checks

```bash
python3 -m venv .venv && .venv/bin/pip install pytest pyyaml
.venv/bin/python -m pytest
.venv/bin/python tools/catalog_check.py
```

## Layout

| Path                                                                           | Contents                                                   |
| ------------------------------------------------------------------------------ | ---------------------------------------------------------- |
| `slamware_ros2_chassis/core.py`                                                | contract layer entry: lifecycle, gates, all contract calls |
| `slamware_ros2_chassis/motion.py`, `navigation.py`, `mapping.py`, `sensors.py` | rules per area                                             |
| `slamware_ros2_chassis/config.py`                                              | every configuration key, default and check                 |
| `slamware_ros2_chassis/backend.py`                                             | interface to the device side                               |
| `slamware_ros2_chassis/fake_backend.py`                                        | in-process fake chassis                                    |
| `slamware_ros2_chassis/ros2_backend.py`, `ros2_transport.py`                   | vendor ROS 2 node backend and its rclpy transport          |
| `slamware_ros2_chassis/contracts.py`, `provider.py`                            | Robonix wiring                                             |
| `spec/`, `tests/conformance/`                                                  | shared specification and conformance suite                 |
| `tests/harness.py`, `tests/conftest.py`                                        | this package's conformance fixtures                        |
| `tests/vm/fake_vendor_node.py`                                                 | fake vendor ROS 2 node for stack tests without a device    |
| `scripts/build_vendor_interfaces.sh`                                           | builds the vendor message types from a user-supplied SDK   |
| `tools/`                                                                       | publishing self-checks, see `tools/README.md`              |

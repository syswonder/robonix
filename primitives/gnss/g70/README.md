# Wheeltec G70 GNSS primitive

This primitive publishes the receiver fix, RTK status and velocity on `/gps/fix`, `/gps/rtk_status` and `/gps/velocity`. The bundled Robonix team driver handles serial I/O, NMEA and UBX parsing, and optional NTRIP corrections. See [driver provenance](vendor/README.md) and the [Chinese deployment and contract notes](README-zh.md).

## Build and test

Use Linux with ROS 2 Humble or a compatible ROS 2 installation, `rbnx`, colcon and a ROS-compatible Python with PySerial, PyYAML and gRPC. The build generates the GNSS interface from Robonix's central contracts. Run these commands from the Robonix source root.

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
cd primitives/gnss/g70
rbnx validate .
bash scripts/build.sh
python3 -m pytest -q tests
```

## Deploy

Merge the [managed deployment fragment](deploy.managed.fragment.yaml) into the robot's deployment and set the stable serial device path, baud rate and frame ID. Set `G70_NTRIP_PASSWORD` in the environment if using NTRIP. To use GNSS without corrections, omit the `ntrip` block. To use an existing driver, use the [external driver fragment](deploy.fragment.yaml), which leaves device ownership with that driver.

On the robot, check the three topics, confirm the GNSS antenna frame and verify that stale or invalid measurements are identified in RTK status. For an RTK configuration, check correction and fix state separately.

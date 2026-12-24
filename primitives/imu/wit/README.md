# WIT serial IMU primitive

This primitive supports WIT devices using the standard 11-byte serial frame protocol. It publishes the IMU and compass interfaces and exposes optional magnetic, pressure, altitude and status streams when the device provides them. See [driver provenance](vendor/README.md) and the [Chinese deployment and contract notes](README-zh.md).

## Build and test

Use Linux with ROS 2 Humble or a compatible ROS 2 installation, `rbnx`, colcon and a ROS-compatible Python with PySerial, PyYAML and gRPC. The build generates the required ROS 2 interfaces from the package manifest. Run these commands from the Robonix source root.

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
cd primitives/imu/wit
rbnx validate .
bash scripts/build.sh
python3 -m pytest -q tests
```

## Deploy

Merge the [managed deployment fragment](deploy.fragment.yaml) into the robot's deployment. Set the stable serial device path, baud rate and frame ID to match the hardware. Configure the mount transform in the robot deployment. Use the [external driver fragment](deploy.external.fragment.yaml) when another process already owns the serial device.

On the robot, check the IMU stream, frame ID, angular velocity units and the status reported when the device is disconnected. Verify optional streams against the installed device's output configuration.

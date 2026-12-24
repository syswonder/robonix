# primitive-lynx_lidar

Robonix 3D lidar primitive for the DeepRobotics Lynx S10. The S10 carries two RoboSense Airy lidars driven by `rslidar_sdk` (`~/rslidar_ws`) on the NX, publishing standard `sensor_msgs/PointCloud2`:

| topic              | frame      | notes                                                        |
| ------------------ | ---------- | ------------------------------------------------------------ |
| `/airy_201/points` | `airy_201` | front lidar — vertical scan (pitched +90°), default source   |
| `/airy_202/points` | `airy_202` | back lidar — vertical mount facing backward                  |
| `/LIDAR/POINTS`    | —          | robot LIO-fused cloud (only while the perception stack runs) |

Exposed Robonix capabilities: `robonix/primitive/lidar/lidar3d` (one lidar, configurable) and, when the deployment sets `scan_topic`, `robonix/primitive/lidar/lidar` (2D `LaserScan` for engines such as slam_toolbox that cannot consume a cloud).

The deployment may run its own scan merger (for example `lio_cloud_merge.py`) to publish `/scanner/cloud_merged` and `/scanner/scan_nav`. It is not shipped with this package; point `points_topic` / `scan_topic` at its topics and start it with the deployment, or leave `scan_topic` unset for a 3D-only provider.

## External dependencies

| dependency                            | pinned version      | source                                             | how it is used                                                                                                                                                                                                               |
| ------------------------------------- | ------------------- | -------------------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `rslidar_sdk`                         | v1.5.20 (`8b4b4b7`) | <https://github.com/RoboSense-LiDAR/rslidar_sdk>   | `scripts/install.sh` downloads the pinned commit into `$RSLIDAR_WS/src/rslidar_sdk`, applies the XYZIRT/BEST_EFFORT patches, writes `config/rslidar_config.yaml`, and builds with colcon; the driver runs as a managed child |
| `rs_driver`                           | v1.5.20 (`897b14d`) | <https://github.com/RoboSense-LiDAR/rs_driver>     | submodule of `rslidar_sdk`; fetched and locked explicitly at this commit into `$RSLIDAR_WS/src/rslidar_sdk/src/rs_driver`                                                                                                    |
| `rslidar_msg`                         | v1.5.10 (`fe8a95c`) | <https://github.com/RoboSense-LiDAR/rslidar_msg>   | downloaded and built alongside the driver for `rslidar_msg/msg/RslidarPacket`                                                                                                                                                |
| ROS 2 Humble, `colcon`, `libpcap-dev` | system install      | <https://docs.ros.org/en/humble/Installation.html> | driver and primitive build/runtime (`sudo apt install python3-colcon-common-extensions libpcap-dev` for the build)                                                                                                           |
| `rbnx` + `robonix-api`                | Robonix install     | <https://github.com/syswonder/robonix>             | primitive runtime (`rbnx path robonix-api`)                                                                                                                                                                                  |
| RoboSense Airy lidars                 | hardware (UDP)      | —                                                  | point cloud and IMU source                                                                                                                                                                                                   |

The driver is not vendored in the package: `scripts/install.sh` downloads the pinned commits on demand (shallow, single-commit fetch, into the workspace), trying GitHub directly unless `RSLIDAR_GIT_MIRROR` is set. An existing workspace source tree is reused, so an offline machine must pre-populate `$RSLIDAR_WS/src/rslidar_sdk` (including `src/rs_driver`) and `$RSLIDAR_WS/src/rslidar_msg`. Keep the pins at the top of `scripts/install.sh` in sync when upgrading the driver. `rbnx codegen` (build) additionally needs the Robonix source tree registered with `rbnx setup`.

## Build & run

```sh
rbnx codegen -p . --mcp
bash scripts/start.sh
```

If the driver workspace is missing (fresh NX, wiped `~/rslidar_ws`), `scripts/start.sh` runs `scripts/install.sh` automatically: it downloads the pinned `rslidar_sdk`, `rs_driver` and `rslidar_msg` commits into the workspace, applies the package config and patches (XYZIRT, BEST_EFFORT publishers, Airy ports/host address) and builds with `ENABLE_IMU_DATA_PARSE=ON`. The install is idempotent — nothing happens once the binary exists — and can also be run by hand:

```sh
bash scripts/install.sh            # install if missing
FORCE=1 bash scripts/install.sh    # re-apply config/patches and rebuild
```

Overrides: `RSLIDAR_WS` (default `~/rslidar_ws`), `ROS_SETUP`, `RSLIDAR_SDK_REF` / `RSLIDAR_MSG_REF` / `RSLIDAR_RS_DRIVER_REF` (pinned commits), `RSLIDAR_GIT_MIRROR` (empty by default = fetch github.com directly), `LIDAR_HOST_IP` (default `10.21.33.100`), `RSLIDAR_KEEP_CONFIG=1`, `LYNX_LIDAR_AUTO_INSTALL=0` to disable auto-install. Source of truth for the driver config: `config/rslidar_config.yaml`.

`scripts/start.sh` sources ROS and `~/rslidar_ws`, then runs the primitive. Driver INIT launches `rslidar_sdk_node` and the `base_link -> airy_201` static TF; Driver SHUTDOWN stops only these owned processes. It never kills processes by name. Set `managed_driver: false` to consume an externally managed cloud. Otherwise `lidar_executable`, `lidar_config` and `run_dir` configure the owned driver. A device lock rejects a second managed instance; a helper crash stops the primitive.

Example config for the raw front cloud:

```yaml
managed_driver: true
points_topic: /airy_201/points
qos: reliable
sentinel_timeout_s: 10.0
lidar_config: /path/to/front_lidar.yaml
```

Example config for a deployment scan merger:

```yaml
points_topic: /scanner/cloud_merged
qos: best_effort
scan_topic: /scanner/scan_nav
scan_qos: best_effort
```

See `CAPABILITY.md`. The rslidar topics have no flowing data until the lidar is powered and returning UDP; the primitive stays Deferred until then.

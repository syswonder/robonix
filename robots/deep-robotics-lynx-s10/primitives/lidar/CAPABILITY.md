---
description: Lynx S10 lidar primitive — exposes rslidar_sdk PointCloud2 as lidar3d and optionally a 2D scan as lidar
---

# lynx_lidar — Lynx S10 lidar primitive

The S10 carries two RoboSense Airy lidars driven by `rslidar_sdk` (`~/rslidar_ws`) on the NX, which publishes standard `sensor_msgs/PointCloud2`:

| topic              | frame      | notes                                                                                          |
| ------------------ | ---------- | ---------------------------------------------------------------------------------------------- |
| `/airy_201/points` | `airy_201` | front lidar — mounted vertically (pitch +90°), scans a vertical disc                           |
| `/airy_202/points` | `airy_202` | back lidar — mounted vertically facing backward (same bracket rotated 180° about base_link Z)  |
| `/LIDAR/POINTS`    | —          | robot LIO-fused point cloud, published only while the perception stack runs (alternate source) |

After confirming the stream is alive, this primitive declares one of these topics as `robonix/primitive/lidar/lidar3d`. If the deployment configures `scan_topic`, it additionally declares that 2D scan as `robonix/primitive/lidar/lidar` (for engines such as slam_toolbox that consume only `LaserScan`).

A deployment-side merger such as `scripts/lio_cloud_merge.py` may merge the front and rear clouds into `/scanner/cloud_merged` and publish the projected 2D scan on `/scanner/scan_nav`; that script is not shipped with this package. Set `points_topic` / `scan_topic` to those topics only when the deployment starts the merger.

## Interface

### `robonix/primitive/lidar/lidar3d` — topic_out (`sensor_msgs/PointCloud2`)

One-way output stream pointing to the configured source topic (default: front lidar `/airy_201/points`, vertical scan).

### `robonix/primitive/lidar/lidar` — topic_out (`sensor_msgs/LaserScan`)

Optional. Declared only when `scan_topic` is configured, typically pointing to the deployment merger's `/scanner/scan_nav`. When unset, this primitive declares only `lidar3d`.

## Why only one lidar is exposed

The two lidars are in different frames (`airy_201` / `airy_202`); merging the two point clouds into a single `lidar3d` requires TF transforms to a common frame. This primitive does not fuse them itself; that is left to the robot's LIO fusion source (`/LIDAR/POINTS`) or a deployment-side merger. To cover both at once, switch `points_topic` to the fused source or add another provider.

## Config (deployment manifest `config:`)

| key                  | default                                                            | meaning                                                                                                        |
| -------------------- | ------------------------------------------------------------------ | -------------------------------------------------------------------------------------------------------------- |
| `points_topic`       | `/airy_201/points`                                                 | source point cloud topic (front lidar, vertical scan; `/airy_202/points` is the back lidar, vertical backward) |
| `qos`                | `reliable`                                                         | declared QoS for `lidar3d` (`rslidar_sdk` publishes RELIABLE)                                                  |
| `scan_topic`         | empty                                                              | if set, declares that `LaserScan` topic as `lidar2d` (for example `/scanner/scan_nav`)                         |
| `scan_qos`           | `best_effort`                                                      | declared QoS for `lidar2d` (mergers publish sensor-data QoS)                                                   |
| `sentinel_timeout_s` | `15.0`                                                             | timeout waiting for the first point cloud and, when configured, first scan frame                               |
| `managed_driver`     | `true`                                                             | start the lidar and install the front static transform on Driver INIT; false only receives external clouds     |
| `lidar_executable`   | `$RSLIDAR_WS/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node` | lidar driver path                                                                                              |
| `lidar_config`       | unspecified                                                        | driver config file passed through the `config_path` argument                                                   |
| `run_dir`            | `rbnx-build/lidar`                                                 | driver and transform log directory for processes launched by this primitive                                    |

## Note

The driver is installed on demand by `scripts/install.sh` (called by `scripts/start.sh` when the binary is missing) from pinned upstream commits; no third-party source is vendored in the repository. The rslidar_sdk node can be up and have registered its publishers, but if the lidar is not powered or no UDP data arrives, no point cloud actually appears on the topic; this primitive stays `Deferred` until point clouds really flow. When `scan_topic` is configured, both streams must be confirmed before either contract is declared; if either stream has no data, the primitive stays `Deferred` instead of advertising an empty endpoint.

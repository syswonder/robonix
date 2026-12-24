---
description: Lynx S10 3D lidar primitive — exposes rslidar_sdk PointCloud2 as lidar3d
---

# lynx_lidar — Lynx S10 3D lidar primitive

The S10 carries two RoboSense Airy lidars, driven by `rslidar_sdk` (`~/rslidar_ws`) on the NX, which already publishes standard `sensor_msgs/PointCloud2`:

| topic              | frame      | notes                                                                                          |
| ------------------ | ---------- | ---------------------------------------------------------------------------------------------- |
| `/airy_201/points` | `airy_201` | front lidar — mounted vertically (pitch +90°), the scan plane is a vertical disc               |
| `/airy_202/points` | `airy_202` | back lidar — mounted flat (yaw 180°), the scan plane is a horizontal 360° disc                 |
| `/LIDAR/POINTS`    | —          | robot LIO-fused point cloud, published only while the perception stack runs (alternate source) |

After confirming the stream is alive, this primitive declares one of these topics as `robonix/primitive/lidar/lidar3d`.

## Interface

### `robonix/primitive/lidar/lidar3d` — topic_out (`sensor_msgs/PointCloud2`)

One-way output stream to the configured source topic (default front lidar `/airy_201/points`, vertical scan).

## Why only one lidar is exposed

The two lidars are in different frames (`airy_201` / `airy_202`); merging the two point clouds into a single `lidar3d` requires TF transforms to a common frame. This primitive does not fuse them itself; that is left to the robot's LIO fusion source (`/LIDAR/POINTS`) or a later TF merge layer. To cover both at once, switch `points_topic` to the fused source or add another provider.

## Config (deployment manifest `config:`)

| key                  | default                                                            | meaning                                                                                                      |
| -------------------- | ------------------------------------------------------------------ | ------------------------------------------------------------------------------------------------------------ |
| `points_topic`       | `/airy_201/points`                                                 | source point cloud topic (front lidar, vertical scan; `/airy_202/points` is the back lidar, horizontal scan) |
| `qos`                | `reliable`                                                         | declared QoS (rslidar_sdk is RELIABLE)                                                                       |
| `sentinel_timeout_s` | `15.0`                                                             | timeout waiting for the first point cloud frame                                                              |
| `managed_driver`     | `true`                                                             | start the lidar and install the transform on Driver INIT; false only receives external point clouds          |
| `lidar_executable`   | `$RSLIDAR_WS/install/rslidar_sdk/lib/rslidar_sdk/rslidar_sdk_node` | lidar driver path                                                                                            |
| `lidar_config`       | unspecified                                                        | driver config file passed through the config_path argument                                                   |
| `run_dir`            | `rbnx-build/lidar`                                                 | driver and transform logs launched by this primitive                                                         |

## Note

The rslidar_sdk node can be up and have registered its publishers, but if the lidar is not powered or no UDP data arrives, no point cloud actually appears on the topic; this primitive stays `Deferred` until point clouds really flow.

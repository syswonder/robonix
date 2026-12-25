---
description: SLAM mapping — turns robot sensor streams into a live 2D occupancy grid, 3D point cloud, and SLAM-corrected pose; persists named maps for re-localization.
---

# mapping_rbnx — capability surface

For deployment and operator workflows, start with the [English README](README.md) or [Simplified Chinese README](README_zh.md). [config.spec](config.spec) defines deployment fields.

SLAM mapping service. Turns wheeled/legged-robot sensor streams into a live 2D occupancy grid, a 3D point cloud, and a SLAM-corrected pose, all under a fixed, algorithm-agnostic contract surface. Persists named maps so a robot can re-localize against a previously-built map across restarts.

The active SLAM engine is config-selectable (`algo`); consumers never see which engine runs — they only bind the `robonix/service/map/*` contracts.

## Provides (declared on atlas)

| contract                                  | transport  | payload                                                              | notes                                                                                                                                                                                                                                                                                                                                                                                           |
| ----------------------------------------- | ---------- | -------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `robonix/service/map/driver`              | grpc       | Driver lifecycle                                                     | INIT/SHUTDOWN                                                                                                                                                                                                                                                                                                                                                                                   |
| `robonix/service/map/occupancy_grid`      | ros2 topic | `nav_msgs/OccupancyGrid`                                             | 2D grid (lidar + depth fusion)                                                                                                                                                                                                                                                                                                                                                                  |
| `robonix/service/map/pointcloud`          | ros2 topic | `sensor_msgs/PointCloud2`                                            | 3D fused cloud                                                                                                                                                                                                                                                                                                                                                                                  |
| `robonix/service/map/pose`                | ros2 topic | `geometry_msgs/PoseWithCovarianceStamped`                            | SLAM-corrected, map frame; can jump on loop closure                                                                                                                                                                                                                                                                                                                                             |
| `robonix/service/map/odom`                | ros2 topic | `nav_msgs/Odometry`                                                  | SLAM-corrected, odom frame; continuous between closures                                                                                                                                                                                                                                                                                                                                         |
| `robonix/service/map/lifecycle`           | ros2 topic | `map/msg/MapLifecycle`                                               | `{map_id, mode, generation}`, latched (transient_local): current map identity for consumers keying state by map (scene). Re-published on init / load / reset / mode switch; `generation` bumps whenever the map origin may have changed (mapping-mode session start, reset) and is persisted per named map, so a localization round-trip keeps the same value. Bridge-owned + algo-independent. |
| `robonix/service/map/save_map`            | grpc + mcp | `map_id, note → ok, map_id, detail`                                  | snapshot the live map under a stable id                                                                                                                                                                                                                                                                                                                                                         |
| `robonix/service/map/list_maps`           | grpc + mcp | `→ ok, detail, maps_json`                                            | list saved map metadata by map id; artifacts remain opaque                                                                                                                                                                                                                                                                                                                                      |
| `robonix/service/map/get_pose_candidates` | grpc + mcp | `→ ok, detail, map_id, generation, needs_selection, candidates_json` | slam_toolbox cached run Top-K while awaiting an initial pose                                                                                                                                                                                                                                                                                                                                    |
| `robonix/service/map/load_map`            | grpc + mcp | `map_id, mode, [x,y,theta] → ok`                                     | load for localization; slam_toolbox also supports verified continuation with mode=mapping                                                                                                                                                                                                                                                                                                       |
| `robonix/service/map/switch_mode`         | grpc + mcp | `mode → ok, detail`                                                  | engine-specific mapping/localization transition; see README                                                                                                                                                                                                                                                                                                                                     |
| `robonix/service/map/pose_estimate`       | grpc + mcp | `x, y, theta → ok`                                                   | seed a pose so localization re-converges                                                                                                                                                                                                                                                                                                                                                        |

`get_pose_candidates` is defined in this package at `capabilities/get_pose_candidates.v1.toml` and `capabilities/lib/map/srv/GetPoseCandidates.srv`. All three package manifests reference that same local contract; `rbnx codegen` and `rbnx boot` merge it with the standard Robonix contracts.

Every `algo` backs this **same** surface (an adapter node is spawned when an engine can't natively publish a contract), so `scene` / `nav` are engine-agnostic.

## Consumes (via atlas discovery)

Resolved at `Driver(CMD_INIT)` from `sensor_providers` — only bound roles are looked up. Topic names are **never** hardcoded; they come from the selected Atlas provider.

| config flag      | contract                                    | role                                                                             |
| ---------------- | ------------------------------------------- | -------------------------------------------------------------------------------- |
| `lidar3d`        | `robonix/primitive/lidar/lidar3d`           | 3D point cloud (e.g. MID-360)                                                    |
| `lidar2d`        | `robonix/primitive/lidar/lidar`             | 2D LaserScan                                                                     |
| `imu`            | `robonix/primitive/imu/imu`                 | IMU (lio engines)                                                                |
| `depth`          | `robonix/primitive/camera/depth`            | depth image                                                                      |
| `rgb`            | `robonix/primitive/camera/rgb`              | rgb image                                                                        |
| `odom`           | `robonix/primitive/chassis/odom`            | external odom; slam_toolbox requires odom TF, RTAB-Map can use internal odometry |
| `scan_converter` | `robonix/service/lidar/scan_converter/scan` | projected LaserScan, alternative to lidar2d                                      |

Make required providers available before INIT and check resolved inputs. Required sensor-policy validation can fail initialization; a missing required scan cannot produce a usable slam_toolbox session.

## Config (`config:` block → `Driver(CMD_INIT, config_json)`)

```yaml
config:
  sensor_providers:
    lidar2d: front_lidar
    rgb: front_camera
    depth: front_camera
    odom: chassis
  occupancy_sources: [lidar]           # lidar | depth | both
  params_file: config/rtabmap_params.yaml
  rtabmap_params:
    Grid/FootprintLength: 0.84
    Grid/FootprintWidth: 0.60
```

`sensor_providers` is the only required sensor-selection block. Its keys enable roles and its values pin Atlas provider IDs. Copy [`config/rtabmap_params.template.yaml`](config/rtabmap_params.template.yaml) to the robot deployment and reference that copy with `params_file`. The upstream template is never loaded at runtime. Inline `rtabmap_params` applies last.

### Sensor provider roles

Each key maps to an Atlas contract. Include both `rgb` and `depth` for RGB-D.

| key       | atlas contract                    | feeds rtabmap |
| --------- | --------------------------------- | ------------- |
| `lidar2d` | `robonix/primitive/lidar/lidar`   | `scan` (2D)   |
| `lidar3d` | `robonix/primitive/lidar/lidar3d` | `scan_cloud`  |
| `rgb`     | `robonix/primitive/camera/rgb`    | `rgb` image   |
| `depth`   | `robonix/primitive/camera/depth`  | `depth` image |
| `imu`     | `robonix/primitive/imu/imu`       | `imu`         |
| `odom`    | `robonix/primitive/chassis/odom`  | `odom`        |

The legacy `sensors` boolean block remains accepted for migration, but new deployments should use only `sensor_providers`.

`occupancy_sources` is a separate policy. It accepts `lidar`, `depth`, or both, and fails initialization if Atlas did not resolve a requested source. Omitting it preserves the legacy automatic choice for existing deployments.

`deskew_lidar: true` requires a per-point `t`, `time`, `stamps`, or `timestamp` field. External odom drives TF deskewing; without external odom the ICP node uses its motion estimate.

## Map operations (`save_map` / `load_map` / `pose_estimate`)

Runtime RPC+MCP controls for managing maps without re-deploying. All three are callable any time after init, by gRPC (scene / programmatic) or MCP (pilot / LLM). Maps live under `{MAPPING_MAPS_DIR}/<map_id>/` (rtabmap.db + occupancy pgm/png + cloud pcd + meta), one directory per `map_id` — the same id scene keys its semantic objects to.

- **save_map** `(map_id, note)` → `(ok, map_id, detail)`. Roam to build coverage, then checkpoint the live spatial artifact under `map_id`. The provider may use RTAB-Map internally, but callers treat the artifact as opaque. Non-destructive — mapping continues.

- **load_map** `(map_id, mode, [x,y,theta])` → `(ok, detail)`. For slam_toolbox, `mode=mapping` starts verified incremental mapping from the saved graph. RTAB-Map coerces this operation to localization. Otherwise switch onto a saved map in localization mode through a private runtime copy, keeping the published artifact immutable and its map frame stable across runs. Pass `has_initial_pose` + `x,y,theta` to seed convergence. **Localization engine (`localizer:`).** With the default `none` the SLAM engine localizes in its own map, which needs a pose seed close enough for scan matching to converge. Setting `amcl` (nav2) or `beluga` (beluga_amcl, interface compatible) makes `load_map` serve the saved occupancy grid through `map_server` and run a particle filter over it (slam_toolbox only: RTAB-Map relocalizes against its own database and ignores `localizer`). The difference that matters: **`load_map` without an initial pose then triggers global localization** — the service first matches a live scan against the saved grid, then uses the particle filter and candidate/operator confirmation when needed. Multiple live scans verify the recovered pose before engine handover. The filter has `tf_broadcast: false` and is stopped after handover; the SLAM engine owns the public `map → odom`. Cost is CPU only: 500-2000 particles, tens of MB, no database, no GPU.

- **get_pose_candidates** `()` → `(ok, detail, map_id, generation, needs_selection, candidates_json)`. Read the cached Top-5 result of the current initial-localization run. This operation never starts a search or waits for scanning. It is supported only when `algo: slam_toolbox`; other engines return `ok=false` without running the matcher. If initial localization is already confirmed, return an empty list immediately. Otherwise, if the best match passes both the score threshold (`MAPPING_STATIC_MATCH_MIN`, default 0.75) and the lead over the runner-up (`MAPPING_STATIC_MATCH_MARGIN`, default 0.08), `needs_selection=false` and `candidates_json="[]"`: automatic localization can use that match and there is no operator choice. Otherwise `candidates_json` is a JSON array of up to five `{rank, x, y, theta, score}` objects, in descending score order. Rank starts at 1; x/y are metres and theta is radians in the map frame; score is in [0, 1]. Searching, verification, handover and completed runs return no selectable candidates. A new Relocalize discards the previous run. Scene or any other client should compare `map_id` and `generation` with the current `map/lifecycle` before sending a chosen pose through **pose_estimate**. A successful `pose_estimate` response means the pose was received; clients must wait for localization and live scan verification before treating it as a confirmed location.

- **pose_estimate** `(x, y, theta)` → `(ok, detail)`. Publish a pose guess (map frame) to `/initialpose` so rtabmap's localization re-converges — global relocalization, kidnapped-robot recovery, or refining a rough operator guess. rtabmap snaps the guess to the true pose via scan matching.

## Map persistence (`map_id`)

A named map is stored under `{MAPPING_MAPS_DIR}/{map_id}/`:

```
maps/lab_3f/
  rtabmap.db       SLAM graph, algo: rtabmap (relocalization + continued mapping)
  posegraph.*      SLAM graph, algo: slam_toolbox (.posegraph + .data)
  occupancy.pgm    nav2 map_server image (0=occ, 254=free, 205=unknown)
  occupancy.yaml   nav2 map_server metadata
  occupancy.png    same image, double-click to preview offline
  cloud.pcd        fused 3D cloud, where supported by the backend/input
  meta.yaml        map_id, engine, saved_at, frame_id, resolution, size, origin
```

Graph artifacts differ by engine; occupancy artifacts use common names. A 3D cloud is available only where the backend/input supports it. Consumers resolve capabilities rather than choosing engine-specific artifact paths. `meta.yaml` records which engine wrote the map (`engine:`), `list_maps` reports it per map, and `load_map` refuses a map built by another engine, naming both sides. Maps saved before the field existed hold an `rtabmap.db` and are read as `rtabmap`.

- **`map_mode: mapping`** starts fresh by default. RTAB-Map creates a fresh private runtime database. slam_toolbox can instead continue a saved graph with `mapping_base_map_id`, after verified initial localization. Call `save_map(map_id)` to publish a new immutable spatial artifact.
- **`map_mode: localization`** requires `map_id`; RTAB-Map copies the saved db to a private runtime DB, while slam_toolbox uses its verified initialization and graph handover workflow. The saved artifact and its map-frame origin remain unchanged across restarts.
- Omit `map_id` for normal fresh mapping. Set it only when intentionally booting directly into localization of a previously saved map.

**Binding contract:** after `load_map(map_id)`, scene binds its semantic objects to the same id. During fresh mapping there is no saved map identity.

## Deployment targets

Selected by the deploy entry's `manifest:` field (see the package manifests):

| target                | manifest                              | build / start                               |
| --------------------- | ------------------------------------- | ------------------------------------------- |
| x86_64 + docker       | `package_manifest.yaml` (default)     | `docker/Dockerfile` / docker run            |
| arm64 Jetson + docker | `package_manifest.jetson-docker.yaml` | `docker/Dockerfile.jetson` / docker run     |
| arm64 Jetson + native | `package_manifest.jetson-native.yaml` | host ROS2 + apt rtabmap / `start_native.sh` |

## What this does NOT do (deliberately)

- **No path planning / navigation** — that's `nav` (simple_nav / nav2_wrapper), which consumes this map.
- **No semantic labels** — that's `scene`; this is the spatial substrate.
- **No automatic map selection / multi-map merge** — global initialization searches within the selected saved map.
- **`fastlio2` is broken (drift)** — kept reachable for repro only; use `rtabmap` (or `dlio` for a 3D Livox real-robot path).

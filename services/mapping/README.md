# Robonix Map Service

[Simplified Chinese](README_zh.md)

Build maps and localize a robot with **RTAB-Map** or **slam_toolbox**. The service discovers sensors through Atlas and exposes stable `robonix/service/map/*` capabilities to Navigation, Scene and other clients.

| Choose                          | Inputs                                                           | Main workflows                                                                                                    |
| ------------------------------- | ---------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------- |
| [slam_toolbox](#slam_toolbox)   | 2D LaserScan + odometry TF; a projected 3D lidar scan also works | Global initial localization, fresh/incremental mapping, checkpoints, regional rebuilding, navigation-grid editing |
| [RTAB-Map](#rtab-map) (default) | 2D/3D lidar and/or RGB-D; external or internal odometry          | 2D/3D mapping, database localization, pose seeding                                                                |

A 3D cloud output depends on the engine and inputs; slam_toolbox builds a 2D map. The repository also retains two earlier 3D lidar–IMU backends: **DLIO** (Direct LiDAR-Inertial Odometry) and **FAST-LIO2**, which combine laser scans with inertial measurements to estimate motion and build maps. These are legacy experimental options outside the workflows below; neither supports saved-map localization here, and FAST-LIO2 has known drift in this integration.

## Robonix checkout and dependencies

From the Robonix root, use the CLI built for this checkout (tested with rbnx 1.1.0). Register the same checkout for code generation and for resolving the deployment path.

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
git submodule update --init -- capabilities/lib
rbnx setup "$ROBONIX_SOURCE_PATH"
rbnx path root
rbnx codegen -p "$ROBONIX_SOURCE_PATH/services/mapping" --mcp --ros2
```

Replace the old service URL and branch with `path: ${ROBONIX_SOURCE_PATH}/services/mapping` in the robot manifest. Keep its provider name, target manifest, status, sensor bindings and calibration. The default package ID is `robonix.service.mapping` (0.5.0). Both Jetson manifests retain `com.robonix.service.mapping` (0.4.0). The [package contract](capabilities/get_pose_candidates.v1.toml) supplements the shared [map contracts](../../capabilities/service/map). No separate checkout of the mapping repository is needed.

| Package directory                     | Contents                                                                                                  |
| ------------------------------------- | --------------------------------------------------------------------------------------------------------- |
| `src/mapping_rbnx/`                   | Atlas bridge, map store, checkpoint and localization logic, HTTP server and offline UI in `webui_static/` |
| `capabilities/`, `config/`            | Local contract and IDL, parameter templates and platform examples                                         |
| `scripts/`, `launch/`, `driver_shim/` | Build and runtime commands, ROS launch descriptions and sensor adapters                                   |
| `docker/`, `native/`                  | Image recipes, graph tools, mapping and localization nodes                                                |
| `tests/`, `docs/`                     | Regression tests and workflow references                                                                  |

Use Ubuntu 22.04 with [ROS 2 Humble](https://docs.ros.org/en/humble/Installation/Ubuntu-Install-Debs.html) and Python 3.10 for the ROS environment. For Docker, install [Docker Engine](https://docs.docker.com/engine/install/ubuntu/) and let `rbnx build` use the package's `docker/` context. The default base is [ros:humble-ros-base](https://hub.docker.com/_/ros) with a local alias. Jetson Docker uses [dustynv/ros:humble-ros-base-l4t-r36.4.0](https://hub.docker.com/r/dustynv/ros). The default Dockerfile checks tf2 >= 0.25.24 and fetches the [rtabmap_ros](https://github.com/introlab/rtabmap_ros) tag matching the Humble binary version plus `-humble`. The patch applies only to this image.

For native builds use the ROS apt repository above and a Python environment that can import the system ROS packages. Install [PyPI dependencies](docker/requirements.txt) including grpcio 1.80.0, grpcio-tools 1.76.0, protobuf 6.33.6 and MCP 1.x. The launcher adds [robonix-api](../../pylib/robonix-api) from the registered checkout.

```bash
cd "$ROBONIX_SOURCE_PATH/services/mapping"
source /opt/ros/humble/setup.bash
sudo apt install build-essential cmake libeigen3-dev libboost-{serialization,filesystem,system,thread}-dev libtbb-dev python3-colcon-common-extensions \
  ros-humble-{rtabmap-ros,imu-filter-madgwick,tf-transformations,pointcloud-to-laserscan,rmw-zenoh-cpp,rmw-cyclonedds-cpp,nav2-amcl,nav2-map-server,nav2-lifecycle-manager}
sudo apt install 'ros-humble-slam-toolbox=2.6.10-*'
python3 -m pip install -r docker/requirements.txt
```

Check `apt-cache policy ros-humble-slam-toolbox` first for graph-based workflows. If the matching release is missing, use a compatible Humble package source for [slam_toolbox 2.6.10](https://github.com/SteveMacenski/slam_toolbox). Optional [Beluga](https://github.com/Ekumen-OS/beluga) localization requires a compatible Humble `beluga_amcl` installation. For projected scans install [service-pcld2lscan-rbnx](https://github.com/syswonder/service-pcld2lscan-rbnx) separately in the robot deployment. Pin the robot-tested revision providing `robonix/service/lidar/scan_converter/scan`. This package does not prescribe a release for either optional provider.

### Legacy backends

Jetson Docker and the x86 `RBNX_BUILD_VARIANT=fastlio2_full` build install [Sophus 1.22.10](https://github.com/strasdat/Sophus), [GTSAM 4.2](https://github.com/borglab/gtsam), [Livox SDK2 c0796f0](https://github.com/Livox-SDK/Livox-SDK2/tree/c0796f04c143143899c87a773d9f6b7136453c0b), [livox_ros_driver2 2144554](https://github.com/Livox-SDK/livox_ros_driver2/tree/21445540f0d100dc86a7e6df312dd70bbdb4afdf) and [FASTLIO2_ROS2 f516daa](https://github.com/enkerewpo/FASTLIO2_ROS2/tree/f516daac08bc46e50e814a2e7d6c8352ed8141bb) during image build. [The fetch script](docker/fetch_fastlio2.sh) supplies the original FASTLIO2 packages to colcon. These images require network access on a cold build. The default x86 build skips them. Use the standard package scripts for deployment. The legacy Compose example assumes a prebuilt, image-compatible codegen tree and a separate lidar driver.

DLIO requires an externally built Humble workspace providing `ros2 launch dlio dlio.launch.py`. Build the robot's compatible `slam_alt_ws` with colcon and provide its installation at `/ws/install` in a custom image. The original service does not specify a DLIO repository or revision. Verify the package and launch file before selecting this backend.

## Connect the service to a robot

### 1. Prepare sensors, TF and storage

Install/configure Robonix and the robot's sensor primitives first. Values in `sensor_providers` are **deployment provider names**, not ROS topic names. Atlas resolves their topics during initialization. Bind only the inputs you use.

| Role             | Atlas contract                              | Use                                                           |
| ---------------- | ------------------------------------------- | ------------------------------------------------------------- |
| `lidar2d`        | `robonix/primitive/lidar/lidar`             | Native LaserScan                                              |
| `scan_converter` | `robonix/service/lidar/scan_converter/scan` | LaserScan from `service-pcld2lscan-rbnx`                      |
| `lidar3d`        | `robonix/primitive/lidar/lidar3d`           | PointCloud2 for RTAB-Map                                      |
| `rgb`, `depth`   | `robonix/primitive/camera/rgb`, `…/depth`   | Bind both for RGB-D                                           |
| `odom`           | `robonix/primitive/chassis/odom`            | External odometry                                             |
| `imu`            | `robonix/primitive/imu/imu`                 | RTAB-Map internal lidar ICP odometry, with Madgwick filtering |

Use either `lidar2d` or `scan_converter`, never both. For a 3D lidar with slam_toolbox, deploy the scan-converter service separately and bind its output; binding `lidar3d` alone is insufficient.

Confirm the TF chain `odom → base_link → sensor` at sensor timestamps. The odometry provider must supply continuous motion and the odom-to-body transform; binding its topic does not create missing TF. Mapping owns `map → odom`. Match `base_frame` and `odom_frame` to the robot and Navigation, and leave `map_frame` at `map`. Use the same ROS domain, networking and clock throughout; set `use_sim_time: true` only for a deployment using `/clock` consistently.

Check the actual topic names in Atlas after INIT. The usual pose, cloud and lifecycle topics are `/robonix/map/pose`, `/robonix/map/cloud` and `/robonix/map/lifecycle`. RTAB-Map uses `/map` for occupancy and `/rtabmap/odom` for internal odometry. The slam_toolbox relay publishes the effective grid on `/robonix/map/navigation_grid`. External odometry remains with its provider. Recheck scan height, orientation, blind zones, base footprint and time synchronization after changing the lidar or chassis. Keep the transform and footprint parameters in the robot deployment.

Keep map and checkpoint directories on persistent storage. Set these in the **service launch environment**, not in the deployment's `config` block:

```bash
export MAPPING_MAPS_DIR=/absolute/persistent/path/maps
export MAPPING_CHECKPOINT_DIR=/absolute/persistent/path/slam-checkpoints
```

Native defaults are `<package>/maps` and its sibling `slam-checkpoints`. Docker defaults are `/mapping/maps` and `/mapping/slam-checkpoints` in the mounted package. The Docker launcher mounts explicitly configured directories. Back up both stores before replacing a deployment or clearing its package cache.

### 2. Choose a runtime target

Set `manifest:` on the mapping service entry, alongside `path:` and `config:`.

| Target              | Manifest                              | Requirements                                               |
| ------------------- | ------------------------------------- | ---------------------------------------------------------- |
| x86_64 Docker       | `package_manifest.yaml` (default)     | Docker; ROS 2 Humble image built by the package            |
| Jetson arm64 Docker | `package_manifest.jetson-docker.yaml` | Compatible L4T/container environment                       |
| Jetson arm64 native | `package_manifest.jetson-native.yaml` | Host ROS 2 Humble and required engine/development packages |

For native builds, source the host ROS environment first. The build currently checks RTAB-Map and `imu_filter_madgwick` even when selecting slam_toolbox. The slam_toolbox workflows also need slam_toolbox, Nav2 map server, and the chosen optional localizer (`nav2_amcl` or `beluga_amcl`). Graph tools require CMake, a C++ compiler, Eigen, Boost serialization/filesystem/system/thread and TBB. Their CMake configuration requires **slam_toolbox 2.6.10 exactly**; compile against the running engine's Karto/Boost ABI on the target architecture. The package build compiles these tools when slam_toolbox is installed. See [native localization implementation](native/slam_localization/README.md).

The x86 image rebuilds `rtabmap_util` with `docker/rtabmap_ros-evict-local-grids.patch`, which drops the cached local grids of nodes that `Rtabmap/MemoryThr` moved to Long-Term Memory. The Jetson native target runs the host's `ros-humble-rtabmap-ros` without the patch: there the cache grows with the map for as long as a map topic has a subscriber.

### 3. Build, boot and check

Add one of the algorithm configurations below to the robot's existing `robonix_manifest.yaml`, retaining its primitives and other services. Replace all example provider names and map IDs with your deployment's values.

```bash
# Run from the directory containing the robot or scenario manifest.
rbnx build -f robonix_manifest.yaml
rbnx boot -f robonix_manifest.yaml
```

The build uses `rbnx-build/codegen/` and `rbnx-build/slam-graph-tool/` inside this package. Docker mounts it at `/mapping` and regenerates Python protobuf stubs with the target interpreter. Set `RBNX_BUILD_CLEAN=1` for the next build after moving the checkout or changing architecture, ROS ABI or native/container target. Back up persistent data first and keep it outside `rbnx-build/`. Run [the test commands](tests/README.md) in the matching environment.

Open `http://127.0.0.1:8091` on the robot, or tunnel from your workstation:

```bash
ssh -N -L 8091:127.0.0.1:8091 robot-user@robot-host
```

Then open the same URL locally. The page defaults to loopback and has no authentication. Keep that default or protect an explicitly configured `webui_host` with an authenticated deployment overlay. `webui_port: 0` disables HTTP, including the editor and HTTP APIs; capability clients still work.

Before driving, confirm the page reports the intended backend, sensor topics resolve, pose updates, and live laser returns align with walls. Pan by dragging, zoom with the wheel, and double-click to fit. Loading/starting may return before localization finishes: **an accepted request or a map preview is not a verified robot position**. Wait for completion and check fresh scans before navigation.

## slam_toolbox

### Configure fresh mapping

```yaml
service:
  - name: mapping
    path: ${ROBONIX_SOURCE_PATH}/services/mapping
    # manifest: package_manifest.jetson-native.yaml
    config:
      algo: slam_toolbox
      base_frame: base_link
      odom_frame: odom
      sensor_providers:
        lidar2d: front_lidar       # OR scan_converter: pcld2lscan
        odom: base_chassis
      localizer: amcl
      localizer_particles: {min: 500, max: 2000}
      map_mode: mapping
      # For large maps, set to false and save checkpoints manually while stationary.
      checkpoint_auto_save: true
      checkpoint_area_m2: 30
      checkpoint_min_interval_s: 25
      checkpoint_max_interval_s: 60
      checkpoint_keep: 15
```

`localizer: amcl` enables pose-free initialization with a particle-filter fallback; `beluga` is an alternative if installed. The default `none` requires a sufficiently accurate initial pose for native scan matching. AMCL/Beluga assist initialization and stop after handover; they do **not** broadcast TF or track in parallel with the active SLAM engine.

Optional `slam_toolbox_params` tune both mapping and localization:

| Key               | Default | Meaning                                        |
| ----------------- | ------: | ---------------------------------------------- |
| `min_travel_m`    |     0.1 | Translation before adding a graph node, metres |
| `min_heading_rad` |     0.1 | Rotation before adding a graph node, radians   |
| `scan_buffer`     |      30 | Recent scan buffer                             |
| `loop_search_m`   |     2.5 | Loop-closure search radius, metres             |

Other keys are rejected; values must be positive. See [config.spec](config.spec) for validation and defaults. Tilt, invalid-TF and motion guards protect mapping input. `scan_height_guard_enabled: true` additionally rejects scans more than 4 cm above/below the first accepted scan; leave it off for intended body-height changes. Detecting real tilt requires full upstream orientation, not yaw-only TF.

### Build and save the first map

1. Boot with `map_mode: mapping` and no `mapping_base_map_id`, or choose **New mapping session** on the page. This replaces unsaved live work with an empty graph.
2. Drive slowly through the space, revisit recognizable structures and inspect wall/scan alignment. Mapping does not drive the robot.
3. Watch **Checkpoints** for successful backups. Use **Save checkpoint now** before a difficult section.
4. Use **Save** with a new ID, for example `office-v1`. Confirm success in **Maps**. A checkpoint is a recovery version, not a named library map.

### Localize on a saved map, including an unknown starting position

For subsequent boots, replace the startup fields with:

```yaml
map_mode: localization
map_id: office-v1
```

Or choose **Maps → Load** at runtime. With AMCL/Beluga configured and no pose seed, the service searches the saved occupancy using the current scan. A clear match proceeds automatically; ambiguous matches expose up to five numbered pose candidates while the particle filter assists initialization.

1. Put the robot in mapped space with distinctive visible geometry and keep it still for the initial search.
2. If candidates appear, select the correct **position and heading**. If none is correct, use **Set pose estimate**, pressing at the robot location and dragging in its heading, or restart with **Relocalize**. Controlled motion may help the particle-filter fallback where safe.
3. Wait for live-scan verification and engine handover. Candidate acceptance alone is insufficient. The controller uses multiple live scans; only the verified engine publishes the public map transform.
4. Check that fresh returns sit on walls, then resume tasks. **Relocalize** starts a new run and invalidates old candidates if the robot was carried or localization is wrong.

During saved-map localization, the service also monitors fresh, timestamp-aligned scan evidence. Sustained disagreement or stale inputs can withdraw localization trust and trigger a new localization run; inspect the status before resuming tasks.

Global localization is within the selected map, not automatic selection among maps. Repeated rooms/corridors can require operator confirmation. Edited grids help initialization, but ongoing localization still uses the native graph.

### Continue a saved map

Choose **Maps → Continue mapping**, or boot with:

```yaml
map_mode: mapping
mapping_base_map_id: office-v1
```

The service verifies initial localization against the old map **before** it admits scans to the mapping engine. Resolve candidates as above, wait for handover, drive through additional space and save as `office-v2`. `map_id` alone in mapping mode does not request continuation. The saved base stays unchanged.

**Mode switching:** mapping → localization captures the complete current graph into a private read-only snapshot, including new observations. Switching back continues that snapshot after verified localization. This runtime snapshot is not a named map; use **Save** to retain a deployable version across restarts.

### Recover from a checkpoint

> **For large maps, we recommend disabling automatic checkpoints** (`checkpoint_auto_save: false`). slam_toolbox holds a lock while serializing the full pose graph. As the graph grows, this can delay scan matching and pose updates. After mapping each area, stop the robot, click **Save checkpoint now**, and wait for confirmation before moving on. An interruption can cost you any progress since the last successful save.

Set `checkpoint_auto_save: false` in the mapping config to disable automatic checkpoints on resume, area growth and periodic saves. **Save checkpoint now**, named map saves, restore and SLAM monitoring remain available. Switching to localization still saves the current graph. Automatic saving defaults to enabled.

Automatic checkpoints trigger at 30 m² of newly known coverage, no more often than every 25 s, with a 60 s periodic fallback when revisiting known space. Defaults retain 15 complete graph snapshots **per session**. Older sessions are not automatically deleted. Budget storage for full graphs and scan data.

1. Open **Checkpoints**. Select the current session, restore-source session, or **All history**; confirm the map/session and thumbnail before restoring.
2. Choose **Restore**. Unsaved progress will be replaced. Files, hashes, frame compatibility and cold loading are validated first.
3. Review the checkpoint preview. Move the robot into known free space on **that checkpoint**, keep it still, then confirm placement. A preview deliberately has no live pose/scan overlay and does not mean localization has started.
4. Complete candidate selection and live verification. Successful recovery starts a new mapping session from the checkpoint; the source checkpoint remains intact.
5. Rescan as needed, then save under a new map ID.

When a pose correction exceeds 0.5 m or 15°, `get_mode` reports `mapping` with a review reason in `detail`. SLAM continues in a `suspect` session with checkpoints paused. Verify the physical pose, scan alignment and map geometry. Review requires live lidar, odometry, scan gate, TF and mapping engine feedback. A stationary robot can use successive motion-filtered scans with stable odometry TF instead of waiting for another pose. Rebuild the native mapper for the `/slam_toolbox/mapping_progress` topic. Select **Confirm map and resume checkpoints** in the Mapping checkpoints panel to restore the existing checkpoint policy in place. Confirmation keeps all graph constraints. Restore a trusted checkpoint if the map is distorted. Invalid odometry, nonfinite poses and baseline graph faults still stop mapping. Do not reset just to clear an error if the previous map must be retained. Checkpoints use background serialization, validation and atomic publication; serialization still locks the native graph and its cost grows with graph size. They are not a guarantee against all drift or a substitute for backups.

### Rebuild a changed region

Use **Local rebuild** when old sensor observations must be retired, such as furniture removal. Ordinary continuation adds observations and can retain old obstacles. Use grid editing instead for a navigation-only pixel correction.

1. In **Maps**, choose an unedited slam_toolbox source map → **Local rebuild**.
2. On its saved-map preview, draw a rectangle or closed polygon around the changed area. Live overlays are hidden while selecting.
3. Choose **Prepare rebuild** and inspect the **cleared working preview**. This creates a temporary copy, not a library entry, and leaves the saved source unchanged.
4. Place the robot **outside the selected area, in retained known free space** on the cleared preview. Confirm the checkbox, then choose **Localize and start rebuilding**.
5. Resolve localization candidates and wait for verified mapping. Drive into the region to rescan using teleoperation or navigation waypoints. Optional `skill-explore-rbnx` region exploration is a separate deployment.
6. Save the completed result as a new map, then load and inspect it before using it for tasks. Rebuild preparation is temporary; after a restart or map-context change, prepare again.

Historical rays intersecting the selection are invalidated in both native archives. This can also remove observations outside the selection. Empty scans retain graph topology during rebuilding; final save cleans them up and checks connectivity. If saving is refused, keep the session/checkpoints and add connecting observations before retrying. Sources with active separate grid edits are rejected: use an unedited graph source.

### Edit the navigation grid

1. Save a map, then select **Maps → Edit grid** (or `/editor?map_id=office-v1`).
2. Paint obstacles/free/unknown cells, draw walls or rectangles, and inspect the result. Undo/redo is available before saving.
3. Save edits. During saved-map localization, the effective edited grid feeds the map capability and Web UI. An initialization already in progress keeps its original revision; reload/relocalize to initialize using the new one.
4. Export PGM and YAML from the same revision if needed. **Restore** creates a revision without overrides; previous revisions remain available on disk.

Editing preserves map geometry and original graph files. It cannot repair a warped graph, bad odometry or real obstacles still detected by live sensors. During mapping the output remains the live raw grid. For slam_toolbox, Navigation/Scene must resolve the occupancy capability, currently `/robonix/map/navigation_grid`; explicit `/map` overrides bypass the edited grid and must be updated, including Nav2's static layer. The relay also runs with HTTP disabled. Other backends support editing/export only, without automatic application to localization/navigation. Back up `.grid-edits` with the map. See [grid-editor reference](docs/grid-editor.md) for imports, revisions and size limits.

## RTAB-Map

### Configure inputs and deploy

```yaml
service:
  - name: mapping
    path: ${ROBONIX_SOURCE_PATH}/services/mapping
    config:
      algo: rtabmap
      sensor_providers:
        lidar3d: roof_lidar
        odom: base_chassis
        # rgb: front_camera
        # depth: front_camera
      occupancy_sources: [lidar]
      deskew_lidar: true
      params_file: config/rtabmap_params.yaml
      rtabmap_params:
        Grid/FootprintLength: 0.84
        Grid/FootprintWidth: 0.60
```

Copy [the parameter template](config/rtabmap_params.template.yaml) into the **robot deployment repository** at `config/rtabmap_params.yaml` before building, and adjust dimensions for the robot. `params_file` is relative to the deployment manifest; `payload_profile` and inline `rtabmap_params` override it. The upstream template is not loaded automatically. Deskew requires lidar3d per-point timestamps; omit it for 2D/RGB-D or clouds without them. With external odometry it uses odom TF.

For 2D lidar, replace `lidar3d` with `lidar2d` or `scan_converter`. For RGB-D, bind both `rgb` and `depth`; set `occupancy_sources: [depth]` or `[lidar, depth]` according to the resolved inputs. Without bound odometry RTAB-Map uses internal odometry. `localizer`, checkpoints and regional rebuilding described above are slam_toolbox features; RTAB-Map localizes against its own database.

### Heap trimming

`scripts/build.sh` compiles `scripts/libmapping_autotrim.so` for the target (inside the image for docker targets, on the host for jetson-native). `start_engine.sh` preloads it into the RTAB-Map component container by default. The constructor only arms when the Linux process name is `component_conta` (Linux truncates it to 15 characters), so the `ros2 launch`/Python children inherit the preload but stay inert; a detached thread calls `malloc_trim(0)` every 30 s.

RTAB-Map's `MemoryThr` moves old signatures to SQLite but leaves the freed C++ objects in glibc arenas. On Orin NX a bounded run without the trim plateaued near 625 MiB; with it a 30-minute run held ~436-458 MiB, and one explicit trim call returned ~161 MiB. It only returns free pages: the working-memory payload still sets the floor, and the database size is unchanged.

Set `MAPPING_AUTOTRIM=false` to disable it, `MAPPING_AUTOTRIM_INTERVAL_S` to change the period, or `MAPPING_AUTOTRIM_LIB` to point at another build. The `.so` is a build artifact and is not committed.

### Payload retention

`payload_profile` selects how much per-node payload RTAB-Map keeps:

| value            | effect                                                                                                                                                                |
| ---------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `full` (default) | no overlay; retention comes from `params_file` and `rtabmap_params`                                                                                                   |
| `lean`           | sets `Mem/ImageKept`, `Mem/BinDataKept` and `Mem/RawDescriptorsKept` off and caps `Kp/MaxFeatures` at 300; smaller database, lower memory per node and faster mapping |

With `lean`, RTAB-Map still stores the graph, visual words, laser scans and user data, but does not write RGB/depth images or raw feature descriptors for a node. Because the laser scan is kept, a saved lean map can still rebuild its published occupancy grid when reloaded; what is gone is the image/depth payload.

The overlay is applied after `params_file` and before `rtabmap_params`, so a single key can be restored per deployment. To continue a lean map incrementally with the full image/depth payloads, keep the payload switch and restore `Mem/BinDataKept` inline:

```yaml
      payload_profile: lean
      rtabmap_params:
        Mem/BinDataKept: true
```

`full` does not force the keys back on: remove any lean values copied into `params_file`.

### Map, save and localize

1. Start in `map_mode: mapping` (default). Each start creates a fresh runtime database. Drive the area and save as a new map ID.
2. For tasks, boot with `map_mode: localization` plus `map_id`, or choose **Maps → Load**. The saved database is copied to a private runtime path.
3. If localization needs a seed, use **Set pose estimate** with correct heading (`/initialpose` for ROS clients), then inspect live laser alignment. RTAB-Map does not use the slam_toolbox Top-K candidates.
4. To build another map, restart in mapping mode and save under a new ID. A saved library entry is never overwritten.

`load_map` always enters RTAB-Map localization, even if a caller requests mapping. Switching from localization back to mapping can leave the loaded component out of the published map until a loop closure reconnects it; the saved database is not deleted. Prefer a fresh mapping restart for a new map. **Reset** changes the origin to the current robot pose and invalidates previously recorded coordinates. Preserve useful work with **Save** before loading or resetting.

RTAB-Map's runtime database defaults to `/tmp/robonix-mapping-runtime`; it is separate from `<maps>/<id>/rtabmap.db`. The optional RTAB-Map viewer needs an X server; headless operation is supported. Set `MAPPING_ENABLE_VIZ=false` in the launch environment to disable the viewer.

### Optional: separate navigation odometry

For accurate internal ICP localization with lower-latency chassis odometry for Navigation, use this RTAB-Map config instead of binding external odom:

```yaml
algo: rtabmap
base_frame: base_link
odom_frame: odom_icp
navigation_odom_bridge: true
navigation_odom_topic: /odom
navigation_odom_frame: odom
sensor_providers:
  lidar3d: roof_lidar
```

The private odometry is message-only. The chassis owns `odom → base_link`; Mapping computes `map → odom` using timestamp-aligned trajectories. `odom_frame` must differ from `navigation_odom_frame`, and `sensor_providers.odom` must be absent. See [config.spec](config.spec).

## Programmatic use and saved data

Resolve capabilities through Atlas instead of hardcoding ROS/RPC endpoints. The common controls are `save_map`, `list_maps`, `load_map`, `pose_estimate` and `switch_mode`; `get_pose_candidates` is slam_toolbox-only. Its response includes `map_id` and `generation`: reject stale results before submitting a candidate. An empty list may mean searching, verification, success or no operator choice; use localization status rather than treating it as proof of success.

Named maps are engine-tagged; loading a different engine's map is rejected. Saving an existing ID is rejected. Each directory contains `meta.yaml`, `occupancy.{pgm,yaml,png}` and engine artifacts (`rtabmap.db` or `posegraph.posegraph` + `posegraph.data`); 3D exports depend on engine/input. Keep complete directories, including grid-edit revisions and provenance. Consumers should track map lifecycle identity/generation when retaining coordinates across loads, resets and mapping sessions.

For programmatic calls, check response `ok` and `detail`, then monitor asynchronous completion. Advanced session/checkpoint/region controls belong to the [Web API implementation](src/mapping_rbnx/webui.py), not new shared RPC contracts. [CAPABILITY.md](CAPABILITY.md) describes the capability surface; [config.spec](config.spec) is the full deployment configuration reference.

## Troubleshooting

| Symptom                                   | Check / recovery                                                                                                                                                                         |
| ----------------------------------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| No map or scan overlay                    | Verify provider names and capabilities, startup resolved-topic logs, sensor publishing, ROS domain, clock and TF at scan timestamps. slam_toolbox needs LaserScan, not just PointCloud2. |
| Scans rejected or no new mapping nodes    | Check tilt/full sensor TF, optional height guard, odometry jumps and timestamp order; distinguish scan-gate rejection from normal travel thresholds.                                     |
| Global localization remains ambiguous     | Use distinctive mapped geometry; select position **and heading**, seed manually or restart localization. Do not lower verification thresholds to force a result.                         |
| Map visible but robot not ready           | Inspect localization status and fresh scans. Checkpoint/region previews and request acceptance do not establish position.                                                                |
| Continuation starts an empty map          | Use `mapping_base_map_id` or **Continue mapping**; `map_id` alone is ignored in mapping mode.                                                                                            |
| No checkpoints listed after restart/load  | Try **All history** and confirm the persistent checkpoint directory. Current-session scope intentionally excludes unrelated sessions.                                                    |
| Mapping marked suspect                    | Inspect odometry, scan alignment and graph deformation; restore a verified earlier checkpoint.                                                                                           |
| Region initialization refused             | Start outside the selection on retained **free, known** cells in the cleared preview; use an unedited graph source and reprepare expired selections.                                     |
| Rebuilt map refuses to save               | Inspect connectivity/finalization detail; rescan connections before saving again. Keep the source and checkpoints.                                                                       |
| Edited obstacles do not affect Navigation | Use saved-map localization; rebind occupancy capability or update hardcoded `/map` overrides to the navigation grid. RTAB-Map edits are export-only.                                     |
| Saved map missing or engine mismatch      | Confirm `MAPPING_MAPS_DIR`, container mounts, map ID and engine artifacts. Copying occupancy images alone cannot restore a native graph.                                                 |
| RTAB-Map map disappears after mode switch | Revisit a recognizable area for loop closure, or restart/load the saved version; use fresh mapping for a new map.                                                                        |
| Graph tools fail to load/build            | Rebuild on the target against slam_toolbox 2.6.10 and matching native libraries; do not reuse x86 binaries on Jetson.                                                                    |

## Further reference

- [Tests](tests/README.md): Python/JavaScript test commands and native CTest entry point.

- [Grid editing](docs/grid-editor.md): revisions, import/export and memory/request limits.

- [RTAB-Map cost profiling](docs/rtabmap-profiling.md): replay a saved map and record per-stage time and memory as it grows.

- [Global-localization benchmarks](BENCHMARK.md): datasets and offline evaluation.

- Code: [map operations](src/mapping_rbnx/map_ops.py), [Web API](src/mapping_rbnx/webui.py), [engine launches](launch), [build/start scripts](scripts).

License: MulanPSL-2.0

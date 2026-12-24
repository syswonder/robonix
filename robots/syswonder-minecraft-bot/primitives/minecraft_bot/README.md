# Robonix Minecraft primitive

This package connects a Minecraft Java 1.20.4 Forge client to Robonix 1.2. A Forge Mod captures the rendered framebuffer and GPU depth, applies bounded player controls, and serves a loopback JSON-lines interface. The Python package exposes that client through camera, chassis, perception, and Minecraft primitive contracts.

## Versions

- Minecraft Java 1.20.4
- [Forge 49.2.0](https://files.minecraftforge.net/net/minecraftforge/forge/index_1.20.4.html) for Minecraft 1.20.4. The Gradle wrapper downloads Gradle 8.12.1 and ForgeGradle resolves the development dependencies. For a standalone client, run the Forge installer and select **Install client**.
- JDK 17 (`scripts/build.sh` and `scripts/run-client.sh` probe `JAVA17_HOME`, `JAVA_HOME`, and `/usr/lib/jvm/java-17*`)
- ROS 2 Jazzy on Ubuntu 24.04 (Python 3.12); Humble and Lyrical are also auto-detected by `scripts/start.sh`
- Target Robonix release: `syswonder/robonix` 1.2

## Build

Use `rbnx` and `robonix-codegen` from the same Robonix checkout. If you have an older code generator installed, set `ROBONIX_CODEGEN_BIN` to the absolute path of the matching binary.

From the Robonix repository root, register the checkout and enter the package. Set `JAVA17_HOME` if JDK 17 is outside the search paths above.

```bash
git submodule update --init capabilities/lib/
rbnx setup .
cd robots/syswonder-minecraft-bot/primitives/minecraft_bot
```

To build the Forge mod alone, run the following command with JDK 17 on `PATH`.

```bash
./gradlew build test compileGameTestJava
```

Copy `build/libs/robonix_minecraft-0.2.0.jar` into the Forge 1.20.4 client's `mods/` directory, then launch the client and join the target world or server. The Mod declares `side="BOTH"`, so Forge servers running compatibility checks should also install the same jar version. All camera capture, movement, and action handlers run strictly on the client.

With `rbnx` installed and configured against a Robonix 1.2 source tree, validate and build the complete package:

```bash
rbnx validate .
rbnx build -p .
```

## Start

The package start entry launches the Forge development client, local viewer, and Python provider. Atlas must already be running:

```bash
rbnx start -p . \
  --endpoint 127.0.0.1:50051 \
  --set ready_timeout_ms=120000
```

The client Mod listens on `127.0.0.1:25576` by default; `scripts/start.sh` reuses a client already listening there instead of launching another one.

The package also starts a local framebuffer viewer at `http://127.0.0.1:8765/`. The page shows the latest JPEG alongside a fixed-scale depth visualization (0–32 blocks; invalid sky pixels are black). Set `RBNX_MINECRAFT_VIEWER_HOST=0.0.0.0` only on a trusted network; non-loopback binds require `RBNX_MINECRAFT_VIEWER_ALLOWED_HOST`.

### Off-screen NVIDIA rendering

Set `RBNX_MINECRAFT_USE_NVIDIA=1` (and optionally `MC_NVIDIA_DISPLAY=:48`) to run the client on a rootless, isolated NVIDIA Xorg server without `sudo` or opening a desktop window. If NVIDIA display setup fails, startup fails closed with exit status `78` instead of falling back to the desktop. See [`docs/offscreen-rendering.md`](docs/offscreen-rendering.md) for details and troubleshooting.

### Optional server-chat bridge

The server-chat bridge is disabled by default (`RBNX_MINECRAFT_CHAT_ENABLED=0`). Set `RBNX_MINECRAFT_CHAT_ENABLED=1` to run it as a non-fatal companion process that forwards addressed player chat (default prefix `@bot`, configurable via `RBNX_MINECRAFT_CHAT_PREFIX`) to `ROBONIX_LIAISON_ENDPOINT` (default `127.0.0.1:50081`) and relays progress back to server chat. Restrict access with `RBNX_MINECRAFT_CHAT_ALLOWED_PLAYERS` (comma-separated UUIDs or player names); exiting the bridge does not stop the driver, viewer, or Minecraft client.

### Elevator systems

The Mod ships both elevator architectures on the dedicated-server loopback interface (`RBNX_MINECRAFT_ELEVATOR_PORT=25577`; set `0` to disable):

- **Redstone controller** (`robonix_minecraft:elevator_controller`): outputs 0/15 redstone signals to command blocks with real block `door_region` observation (`scripts/elevator_controller.py`). See [`docs/elevator-controller.md`](docs/elevator-controller.md).
- **Native moving cabin** (`robonix_minecraft:elevator_station`): vertical station columns tick a smooth moving cabin with doorway obstacle checks and `/robonix_elevator` management commands (`build`, `rename_floor`, and `resize` require OP level 2; Shift+right-click shaft generation also allows creative mode). See [`docs/elevator-multiplayer.md`](docs/elevator-multiplayer.md).

### Generic redstone I/O

The Mod also provides a standalone `robonix_minecraft:redstone_io` block (`0..15` analog or boolean output on `facing`, `0..15` input sensing on the other five faces) plus arbitrary loaded-block signal reading (`redstone_read`) on the loopback TCP interfaces (`25577` server / `25576` client with OP 2). See [`docs/redstone-io.md`](docs/redstone-io.md) and [`scripts/redstone_io.py`](scripts/redstone_io.py).

### Outdoor RTK, Fiducial, and multi-ring LiDAR profile

Use [`package_manifest.outdoor.yaml`](package_manifest.outdoor.yaml) to enable multi-ring LiDAR and simulated RTK. For Atlas discovery, use the shared `robonix/primitive/lidar/lidar3d` for the point cloud and `robonix/primitive/minecraft/rtk_status` for the simulator JSON. The ROS topics and message types stay the same. See the [outdoor contracts](CAPABILITY.md#outdoor-manifest-profile-package_manifestoutdooryaml). The Mod also registers `robonix_minecraft:rtk_base_station`, `rtk_mapper`, `indoor_mapper`, and ArUco 5x5 `fiducial_marker` blocks (assets regenerated by [`scripts/generate_fiducial_assets.py`](scripts/generate_fiducial_assets.py)).

## Configuration Highlights

See [`config.spec`](config.spec) and [`.env.example`](.env.example) for the complete reference:

- **Simulation time & atomic RGB-D**: `use_sim_time` (default `false`) switches sensor, odometry, TF, and ground-truth headers to Minecraft's authoritative 20 Hz `gameTime` clock (`simTimeNanos`) published on `/clock`. While enabled, RGB and depth are captured atomically via `rgbd_snapshot` from a single render frame.
- **Collision LiDAR**: `lidar_topic` (`/minecraft/lidar/scan`), `lidar_frame_id` (`minecraft_view_base`), `lidar_ray_count` (`180`, `[16, 1440]`), `lidar_range_max` (`16.0`, `[1, 64]`). Uses pure geometric collision raycasts with stair/headroom filtering and cliff/pit sensing. Optional `lidar_rings` (default `[]`) configures up to 4 named rings for the outdoor manifest profile.
- **Odometry & ground truth**: `odom_frame_id` (`minecraft_odom`), `base_frame_id` (`minecraft_view_base`), `camera_frame_id` (`minecraft_camera_optical_frame`), `ground_truth_topic` (`/minecraft/ground_truth/pose`). Dynamic TF broadcasts `minecraft_odom -> minecraft_view_base` (level, yaw-only) and `minecraft_view_base -> minecraft_camera_optical_frame` (pitched).
- **Relative drifted odometry**: `odom_relative_origin` (default `false`) integrates spawn-relative odometry starting at `(0, 0, 0, 0)` with optional seeded drift (`odom_linear_drift_rate`, `odom_yaw_drift_rad_per_m`, `odom_drift_seed`). While enabled, world-aligned ENU outputs (`perception/objects`, `ground_truth_topic`, `get_state.navigation_frame`) use `minecraft_world_enu` (no TF link from `odom_frame_id`), and capabilities that convert `minecraft_odom` directly to native `BlockPos` (`*_at_point`, `aim_at_odom_point`, `inspect_route_path`, `search_area_for_object`) fail closed.
- **Nav2 / Twist bridge**: `cmd_vel_topic` (`/cmd_vel`), `cmd_vel_command_duration_sec`, `cmd_vel_timeout_sec`, `cmd_vel_max_linear`, `cmd_vel_max_angular`, `cmd_vel_auto_level_pitch` (default `true`), and `auto_step_jump` (default `true`).
- **Route inspection & area search**: `route_inspection_*` and `search_area_*`.
- **Player combat policy** (env vars, defaults safe): `RBNX_MINECRAFT_PLAYER_ATTACK_MODE=disabled` (`disabled`, `allowlist`, or `all`; local player always excluded), `RBNX_MINECRAFT_PLAYER_CHASE_MODE=bounded` (`bounded` or `until_death`), `RBNX_MINECRAFT_ATTACKABLE_PLAYERS`.

See [`CAPABILITY.md`](CAPABILITY.md) for the full contract-by-contract specification.

## Tests

```bash
PYTHONPATH="$(rbnx path robonix-api):$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types" \
  rbnx-build/codegen-venv/bin/python3 -m unittest discover -s tests -v
```

# Minecraft Forge primitive

This package exposes a Minecraft Forge 1.20.4 client (`side="BOTH"`) through Robonix 1.2 camera, chassis, perception, and Minecraft action contracts.

## Capabilities

- `robonix/primitive/camera/snapshot`
  - Returns the latest client framebuffer as a JPEG `sensor_msgs/Image`.
  - Frame capture is rate-limited and JPEG encoding runs outside the render thread.
- `robonix/primitive/camera/depth_snapshot`
  - Returns GPU depth registered to the first-person view as a little-endian `32FC1` `sensor_msgs/Image` in metres, with sky pixels set to `NaN`.
  - Depth capture is rate-limited and linearization runs outside the render thread.
- `robonix/primitive/camera/rgb`
  - Publishes the first-person view as an uncompressed ROS 2 `rgb8` stream.
- `robonix/primitive/camera/depth`
  - Publishes little-endian `32FC1` metres in the RGB optical frame over ROS 2.
  - When `use_sim_time=false`, RGB and depth are acquired sequentially; either stream remains available if the other capture fails.
  - When `use_sim_time=true`, RGB and depth are acquired atomically via `rgbd_snapshot` from one shared render frame, verified to share the same `simTimeNanos` stamp, and published alongside `/clock`.
- `robonix/primitive/camera/extrinsics`
  - Publishes the timestamped view-base to camera-optical transform, including the player's current positive-down view pitch.
  - Broadcasts the same dynamic transform over `/tf` for standard ROS consumers while the yaw-only navigation base stays level.
- `robonix/primitive/camera/intrinsics`
  - Publishes latched pinhole `sensor_msgs/CameraInfo` matching the depth stream's capture dimensions, vertical FOV, and timestamp.
- `robonix/primitive/lidar/lidar`
  - Publishes a best-effort `sensor_msgs/LaserScan` generated from exact Minecraft collision raycasts (not the rendered depth buffer), with pure geometric stair/headroom filtering and downward cliff/pit-edge sensing.
  - Full 360-degree scan in `lidar_frame_id` (default `minecraft_view_base`), reporting no-return rays as positive infinity. Defaults to 180 rays at 5 Hz and 16 m max range.
  - When `use_sim_time=true`, scan headers preserve exact integer `simTimeNanos` without float rounding. Optional `lidar_rings` (up to 4 named rings) adds multi-ring `PointCloud2` and `low`/`high` `LaserScan` publishers when declared by the outdoor manifest profile.
- `robonix/primitive/chassis/move`
  - Applies forward/backward distances up to 32 blocks through Minecraft key mappings and stops using measured player displacement.
  - `forward_m` is a signed relative distance in blocks: positive moves forward and negative moves backward.
  - `rotate_deg` is a signed relative total yaw angle in degrees: positive turns left/counterclockwise and negative turns right/clockwise.
  - In velocity mode, `linear_x` and `linear_y` are player-relative speeds in blocks per second (combined magnitude \<= `4.317`); `angular_z` and `angular_y` are yaw and pitch rates in radians per second. `duration_sec=0` selects one second; explicit values must be within `[0.05, 30]`. `linear_z` and `angular_x` are unsupported.
  - Distance, turn, and velocity modes cannot be combined. Do not call directly while a navigation goal is active.
- `robonix/primitive/chassis/odom`
  - Publishes level, yaw-only player pose with configurable nominal eye height and derived planar velocity in the configured ROS ENU odometry frame (one block is one metre).
  - Broadcasts the matching dynamic TF `minecraft_odom -> minecraft_view_base` and publishes exact scoring-only pose on `ground_truth_topic` (default `/minecraft/ground_truth/pose`).
  - When `odom_relative_origin=true`, integrates spawn-relative odometry starting at `(0, 0, 0, 0)` with optional seeded Gaussian linear/yaw drift. In this mode, world-aligned ENU payloads (`ground_truth_topic`, `perception/objects`, and `get_state.navigation_frame`) are labeled `minecraft_world_enu` (no TF link from `odom_frame_id`).
  - When `use_sim_time=true`, odometry, TF, ground truth, and sensor headers use Minecraft's 20 Hz `gameTime` clock (`simTimeNanos`) published on `/clock`.
- `robonix/primitive/chassis/twist_in`
  - ROS 2 `geometry_msgs/msg/Twist` input (`cmd_vel_topic`, default `/cmd_vel`, QoS `reliable`) for teleoperation and generic Navigation.
  - Executes bounded latest-command chunks while the chassis lifecycle is active and stops on zero velocity, command timeout, deactivation, or shutdown.
  - Pitch auto-leveling toward 0 deg (`cmd_vel_auto_level_pitch`, default `true`) and 1-block climbable auto-step jumping (`auto_step_jump`, default `true`) are configurable.
- `robonix/primitive/perception/objects`
  - Publishes the complete snapshot of locally discovered semantic blocks (`minecraft:iron_door`, `minecraft:chest`, `minecraft:trapped_chest`, `minecraft:crafting_table`, `minecraft:furnace`, `minecraft:cauldron`, `minecraft:water_cauldron`) with exact registry names, block centres, and one-block extents in `odom_frame_id` (or `minecraft_world_enu` while `odom_relative_origin=true`). Each stable object ID is retained in the primitive's native `BlockPos` map.
  - Also publishes visible live `minecraft:zombie` entities, plus remote `minecraft:player` entities only when permitted by `RBNX_MINECRAFT_PLAYER_ATTACK_MODE` (`disabled` by default, `allowlist`, or `all`). The local player is always excluded.
- `robonix/primitive/minecraft/inventory`
  - Returns all 36 main inventory slots plus offhand slot 40 using exact item registry names. Slots 0-8 are the hotbar; empty slots report `minecraft:air` with count zero.
- `robonix/primitive/minecraft/select_inventory_item`
  - Selects the largest stack matching an exact registry name into the main hand (directly from slots 0-8, or via pick-item swap from slots 9-35) and confirms stability for three client ticks.
- `robonix/primitive/minecraft/get_state`
  - Returns a fresh snapshot of player state in both native `minecraft_world` coordinates and converted ROS ENU (`navigation_frame`, `navigation_x`, `navigation_y`, `navigation_yaw_rad`). `navigation_frame` is `odom_frame_id` when world-aligned, or `minecraft_world_enu` while `odom_relative_origin=true`.
- `robonix/primitive/minecraft/aim_at_block` (v2)
  - Resolves a stable semantic `object_id` to its native `BlockPos` and turns the player until the live crosshair hits that visible, reachable block for three consecutive client ticks without mutating it.
- `robonix/primitive/minecraft/aim_at_odom_point`
  - Aims the live crosshair at a 3D point in world-aligned `minecraft_odom` (`x = floor(east)`, `y = floor(up)`, `z = floor(-north)`) and verifies exact block match. Rejected when `odom_relative_origin=true`.
- `robonix/primitive/minecraft/break_block`
  - Breaks the visible, reachable `minecraft:dirt` or `minecraft:crafting_table` block currently under the crosshair through normal survival interaction. When `collect=true`, walks to the former block centre and waits for synchronized inventory count confirmation.
- `robonix/primitive/minecraft/inspect_route_path`
  - Inspects a bounded planned route corridor in world-aligned `minecraft_odom` using the provider's configured half-width, sample spacing, and block cap, deriving body height from the live player position. Returns an opaque short-lived handle for exact `minecraft:dirt` candidates and a count of non-clearable collision blocks without mutating the world. Rejected when `odom_relative_origin=true`.
- `robonix/primitive/minecraft/clear_route_path`
  - Consumes one short-lived path inspection handle and sequentially revalidates, aims at, and clears each inspected `minecraft:dirt` target within the configured safety bound. Non-dirt blocks are reported and never changed.
- `robonix/primitive/minecraft/search_area_for_object`
  - Searches a flat planar east/north polygon in world-aligned `minecraft_odom` for line-of-sight visible blocks matching exact registry labels without moving the player or force-loading chunks. Semantic labels (including `robonix_minecraft:elevator_controller`, `robonix_minecraft:redstone_io`, `minecraft:iron_door`, chests, crafting table, furnace, and cauldrons) are inserted into the discovery snapshot and return `registered=true` with a stable `object_id`; other labels return native coordinates with `registered=false`. Rejected when `odom_relative_origin=true`.
- `robonix/primitive/minecraft/attack_entity`
  - Resolves a stable entity `object_id` (`minecraft:zombie`, or `minecraft:player` permitted by the local combat policy) to its live UUID and executes cooldown-aware attacks until death or abort (below 4 HP, timeout, attempt cap, or chase bounds unless `RBNX_MINECRAFT_PLAYER_CHASE_MODE=until_death`).
- `robonix/primitive/minecraft/deposit_item` (v2)
  - Deposits an exact positive quantity of any registered item into a visible, reachable chest or trapped chest identified by `object_id`, verifying exact player and container count deltas.
- `robonix/primitive/minecraft/withdraw_item` (v2)
  - Withdraws an exact positive quantity of any registered item from a visible, reachable chest or trapped chest identified by `object_id`, verifying exact player and container count deltas.
- `robonix/primitive/minecraft/inspect_container` (v2)
  - Opens a visible, reachable chest or trapped chest identified by `object_id` and returns every slot's exact registry name and count without modifying contents.
- `robonix/primitive/minecraft/inspect_container_at_point`
  - Same behavior as `inspect_container`, targeting a world-aligned `minecraft_odom` 3D point instead of an `object_id`. Rejected when `odom_relative_origin=true`.
- `robonix/primitive/minecraft/withdraw_item_at_point`
  - Same behavior as `withdraw_item`, targeting a world-aligned `minecraft_odom` 3D point instead of an `object_id`. Rejected when `odom_relative_origin=true`.
- `robonix/primitive/minecraft/deposit_item_at_point`
  - Same behavior as `deposit_item`, targeting a world-aligned `minecraft_odom` 3D point instead of an `object_id`. Rejected when `odom_relative_origin=true`.
- `robonix/primitive/minecraft/fill_water_bottles` (v2)
  - Fills 1 through 3 `minecraft:glass_bottle` items from a visible, reachable `minecraft:water_cauldron` identified by `object_id`, verifying bottle and cauldron-level deltas.

All capabilities are declared by the aggregate `minecraft_mod` provider, which waits until the Forge client has joined a world before becoming ready. Aim, attack, break, container, and bottle-fill actions are mutually exclusive.

## Target identity provenance

For `object_id`-based actions, first call `robonix/system/scene/list_objects` (or read `robonix/primitive/perception/objects`), select the intended object by its label or id, and copy that stable `id` unchanged.

- A camera snapshot may confirm the target visually, but it does not produce a stable object ID.
- `robonix/primitive/minecraft/get_state` reports the player's position, not the target block's position; neither it nor remembered coordinates may be used to construct an `object_id` action target.
- Scene coordinates and `goal_near` poses are for generic navigation only. Stop and refresh `scene/list_objects` when an object ID is unknown or stale.
- For `*_at_point` / `aim_at_odom_point` actions, supply sensor-estimated points in world-aligned `minecraft_odom`.

The Mod binds its local command interface to loopback (`127.0.0.1:25576` by default). The Python provider does not launch or stop the Minecraft client.

## Outdoor Manifest Profile (`package_manifest.outdoor.yaml`)

When deploying with `package_manifest.outdoor.yaml`, the same `minecraft_mod` provider additionally declares:

- `robonix/primitive/lidar/lidar3d` (shared contract, `sensor_msgs/msg/PointCloud2`)
- `robonix/primitive/lidar/lidar_low` (`capabilities/lidar/lidar_low.v1.toml`, `sensor_msgs/msg/LaserScan`)
- `robonix/primitive/lidar/lidar_high` (`capabilities/lidar/lidar_high.v1.toml`, `sensor_msgs/msg/LaserScan`)
- `robonix/primitive/gnss/rtk_fix` (`capabilities/gnss/rtk_fix.v1.toml`, `geometry_msgs/msg/PoseWithCovarianceStamped` in `rtk_frame_id`, default `minecraft_rtk`)
- `robonix/primitive/minecraft/rtk_status` (`capabilities/minecraft/rtk_status.v1.toml`, `std_msgs/msg/String` JSON link status)

The merged scan already uses the shared `lidar` contract. The low and high rings have separate IDs so consumers can discover both on the same provider. For local mapping, bind the point cloud to `scan_cloud` instead of `scan_rings`.

The simulator publishes a local ENU pose with covariance and JSON diagnostics such as sky visibility and base station distance. The shared GNSS contracts expect WGS 84 `NavSatFix` and typed `GnssStatus` messages. Existing ROS subscribers can keep using `/minecraft/gnss/rtk_fix` and `/minecraft/gnss/rtk_status`.

When `use_sim_time=true`, `rtk_fix` headers preserve exact integer `simTimeNanos` and fail closed if missing.

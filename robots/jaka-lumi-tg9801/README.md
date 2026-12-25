# JAKA Lumi + TG-9801 — Robonix deployment

This deployment lives in the Robonix main repository at `robots/jaka-lumi-tg9801`. `build.sh` and `start.sh` locate the main-repo root from their own path and export `ROBONIX_SOURCE_PATH` (defaulting to that root); all packages are resolved from the main-repo source tree via `${ROBONIX_SOURCE_PATH}/...`, so no sibling `../primitive-*` checkouts are needed.

Robonix deployment for the JAKA Lumi 12-DOF mobile manipulator with a TG-9801 gripper, two Orbbec Gemini 2L RGB-D cameras, and a Livox MID-360 3D lidar.

![JAKA Lumi mobile manipulator with a TG-9801 gripper](./assets/robot.jpg)

## Packages

| Instance            | Main-repo package                                | Role                                                                                                 |
| ------------------- | ------------------------------------------------ | ---------------------------------------------------------------------------------------------------- |
| `robot_description` | `primitives/description/robot_description`       | Native `robot_state_publisher`: turns `/joint_states` into TF from the Soma URDF                     |
| `jaka_arm`          | `primitives/arm/jaka_mini`                       | 6-axis arm primitive; owns the single jkrc session and the extended-IO transport used by the gripper |
| `jaka_gripper`      | `primitives/gripper/tg9801`                      | TG-9801 gripper over `transport: extio`, `submodule_id: 1`; serves `robonix/primitive/gripper/*`     |
| `lumi_chassis`      | `primitives/chassis/jaka_lumi`                   | Base odometry, velocity inlet and vendor motion over TCP JSON `:31001`                               |
| `lumi_body`         | `robots/jaka-lumi-tg9801/primitives/body_joints` | Lift column, waist yaw and head yaw/pitch over vendor HTTP `:5000`; publishes `l_1..l_4`             |
| `head_camera`       | `primitives/camera/orbbec`                       | Head-mounted Gemini 2L, `camera_model: gemini2l`, serial pinned in local manifest                    |
| `waist_camera`      | `primitives/camera/orbbec`                       | Torso-mounted Gemini 2L, `camera_model: gemini2l`, serial pinned in local manifest                   |
| `mid360_lidar`      | `primitives/lidar/livox_mid360`                  | Livox MID-360 point cloud and IMU source                                                             |
| `mid360_imu`        | `primitives/imu/livox_mid360`                    | IMU contract over the MID-360 `/livox/imu` stream                                                    |
| `mapping`           | `services/mapping`                               | RTAB-Map 3D lidar SLAM with `lumi_chassis` odometry; publishes the occupancy grid                    |
| `navigation`        | `services/navigation`                            | Nav2 bound to `mapping`, `lumi_chassis` odom and the `mid360_lidar` cloud                            |
| `client_gateway`    | `services/client_gateway`                        | Remote-control gateway with chassis speed limits                                                     |

The arm and gripper are split into two primitives over the same JAKA controller. `jaka_arm` is listed before `jaka_gripper` so Soma activates the arm (and opens the jkrc session) first and stops the gripper before the arm homes on shutdown. The TG-9801 is wired to controller extended-IO submodule 1, so `jaka_arm` starts that slave (`extio_submodule_id: 1`, `extio_autostart: true`) and both primitives publish their joint feedback on `/joint_states` (`topics.joint_states: /joint_states` on the arm, `publish_joint_states: true` on the gripper), together with `lumi_body`, so `robot_state_publisher` builds the full TF tree.

## Hardware addresses

| Part                                | Interface                                                              |
| ----------------------------------- | ---------------------------------------------------------------------- |
| Arm (JAKA Mini 2)                   | jkrc SDK -> `192.168.10.90` (TCP)                                      |
| Lift/waist/head (4 ext-axis motors) | HTTP -> `http://192.168.10.90:5000`                                    |
| Base                                | TCP JSON -> `192.168.10.10:31001` (web UI `http://192.168.10.10:9001`) |
| Head RGB-D (Orbbec Gemini 2L)       | USB 3.0, serial pinned in `robonix_manifest.local.yaml`                |
| Torso RGB-D (Orbbec Gemini 2L)      | USB, serial pinned in `robonix_manifest.local.yaml`                    |
| Livox MID-360                       | Ethernet, address from `LUMI_MID360_IP`                                |

> When connected over WiFi, the DHCP lease `10.5.5.x` belongs to the AP's own pool. Add a static `192.168.10.x/24` address to that connection, otherwise neither `192.168.10.90` nor `192.168.10.10` is reachable: `nmcli connection modify Lumi10000023 +ipv4.addresses 192.168.10.200/24`

## Body axis travel (ext-axis, HTTP `:5000`)

The four body axes are vendor "ext-axis" motors behind `192.168.10.90:5000` (`/api/extaxis/status` reports them in this order).

| ID  | Axis                        | Travel   | Sign                                           |
| --- | --------------------------- | -------- | ---------------------------------------------- |
| 0   | lift (up/down)              | 0-360 mm | 0 = bottom of the column                       |
| 1   | waist (left/right rotation) | ±140°    | 0 = straight ahead                             |
| 2   | head yaw                    | ±180°    | 0 = straight ahead                             |
| 3   | head pitch                  | ±45°     | negative = looking down, positive = looking up |

## URDF meshes (Robonix Hub)

The STL meshes are not committed to the main repository. `urdf/jaka_lumi.urdf` is the lightweight text kept in-tree; its `<mesh filename="meshes/...">` paths resolve to `urdf/meshes/` once the meshes are fetched.

The meshes are published as the Robonix Hub asset `jaka-lumi-tg9801-meshes` (kind `robot_mesh`, version `v1`, robot `jaka-lumi-tg9801`, license `Apache-2.0`). `config/assets.yaml` holds the asset metadata plus the public Hub download `url` and `sha256` (empty until the asset is uploaded and approved). Fetch and unpack them with:

```bash
bash robots/jaka-lumi-tg9801/scripts/fetch_meshes.sh
```

The script caches the archive under `${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}/<sha256>.zip`, verifies its SHA-256, rejects absolute or parent-relative archive paths, and unpacks `urdf/meshes/*` into `urdf/meshes/` (idempotent). Until `url` and `sha256` are filled in, it prints the upload instructions and exits non-zero. `urdf/meshes/` is gitignored.

## Prerequisites

1. **Robonix**: `make install` and `rbnx setup <main-repo-root>`.

2. **ROS 2 packages**:

   ```bash
   sudo apt install ros-humble-rtabmap-ros ros-humble-nav2-bringup \
                    ros-humble-robot-state-publisher ros-humble-rmw-zenoh-cpp
   ```

3. **JAKA SDK 2.3.3beta2**: the arm package does not distribute `jkrc.so` / `libjakaAPI.so`. Place the SDK binaries in `primitives/arm/jaka_mini/jaka_arm/jaka_sdk/aarch64-linux-gnu/` under the main repo root. Without them the arm package's build fails fast and prints the path.

4. **Meshes**: run `bash robots/jaka-lumi-tg9801/scripts/fetch_meshes.sh`.

5. **Credentials and device addresses**: the committed manifest keeps the VLM, JAKA and MID-360 settings as environment placeholders — `${VLM_BASE_URL}`, `${VLM_API_KEY}`, `${VLM_MODEL}`, `${JAKA_WEB_PASSWORD}`, `${JAKA_SDK_PASSWORD}`, `${LUMI_MID360_IP}`. Export those before `start.sh`, or put literal values in a gitignored `robonix_manifest.local.yaml`. Both camera serials stay `serial_number: ""` in the committed manifest so the Orbbec schema check accepts it; pin them in `robonix_manifest.local.yaml` (not via environment variables). Both serials must be pinned: the two Gemini 2L units are identical, so without a serial each provider opens whichever device the driver enumerates first and the second one fails to start. The MID-360 keeps the address it was flashed with, and that differs per batch: Livox's default is `192.168.1.1XX`, XX being the last two digits of the S/N (this unit ...0305 answers on `.105`). Read it off with Livox Viewer 2 or the SDK's `livox_lidar_info_get`; `host_ip` stays empty so the provider resolves the host NIC with `ip route get`.

## Build

```bash
bash robots/jaka-lumi-tg9801/build.sh
```

`build.sh` exports `ROBONIX_SOURCE_PATH` (default: the repo root) and `RBNX_CODEGEN_PYTHON`, prepares the deployment-local venv at `robots/jaka-lumi-tg9801/.venv` with `--system-site-packages` so system `rclpy` stays visible, and runs `rbnx build --no-update-check -f` on `robots/jaka-lumi-tg9801/robonix_manifest.yaml` (or the gitignored local manifest if present).

## Start and acceptance

```bash
bash robots/jaka-lumi-tg9801/start.sh
```

`start.sh` exports `ROBONIX_SOURCE_PATH` (default: the repo root), owns the `rmw_zenohd` router (PID and logs under `robots/jaka-lumi-tg9801/rbnx-boot/`), and boots the manifest with `--no-update-check`. The manifest's `env:` block sets `ROS_DOMAIN_ID`, `RMW_IMPLEMENTATION: rmw_zenoh_cpp` and `UV_DEFAULT_INDEX`, and puts the deployment venv on `PATH`.

Never enable `motion_enabled` on the first power-up. Boot read-only first, verify feedback and TF, then enable one subsystem at a time:

```bash
rbnx caps -v | rg -A6 'jaka_arm|jaka_gripper|lumi_body|lumi_chassis|mid360_lidar|mapping|navigation'
ros2 run tf2_ros tf2_echo base_link Camera3_Link
ros2 run tf2_ros tf2_echo base_link Camera2_Link
ros2 run tf2_ros tf2_echo odom base_link
ros2 run tf2_ros tf2_echo map base_link
```

## Known limitations

- The base's internal 240° laser is closed inside the chassis firmware; mapping and Nav2 obstacle sensing use the MID-360 point cloud instead.
- The vendor navigation (`chassis/move` -> `/api/move`) and the Robonix map have different origins; calibrate with `lumi_chassis.vendor_pose_offset` before mixing them.
- The base has no wheel encoders; `/odom` is the vendor SLAM pose and twist comes from finite differences.

## License

Apache-2.0.

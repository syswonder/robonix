# mid360_lidar_rbnx

Robonix package wrapping the **Livox MID-360** LiDAR (Ethernet, 360° dome, 40 m range, integrated 6-axis IMU). Owns the `primitive/lidar/*` namespace. Publishes the lidar PointCloud2 on the host DDS bus and atlas-registers it under generic contracts so that mapping, navigation, and scene services discover the topic name through atlas — no hardcoded `/scanner/cloud` paths on the consumer side.

The MID-360 also produces an IMU stream (`/livox/imu`, published as a side-effect of the same upstream launch). The `primitive/imu/*` contract surface for that IMU lives in a separate package, [`mid360_imu_rbnx`](https://github.com/syswonder/primitive-livox-mid360-imu-rbnx). Robonix's invariant is "one primitive namespace = one package".

## Capability surface

The `mode` is the abstract communication pattern declared in the contract TOML (`rpc` / `topic_in` / `topic_out`). The `transport` column records how this package realises it on the wire. Both columns matter — the same mode can ride different middleware (e.g. an `rpc` mode can be a gRPC method or an MCP tool).

| Contract                          | Mode      | Transport | Source / handler                                 |
| --------------------------------- | --------- | --------- | ------------------------------------------------ |
| `robonix/lifecycle/driver`        | rpc       | gRPC      | shared `Driver(CMD_INIT, config_json)` lifecycle |
| `robonix/primitive/lidar/lidar3d` | topic_out | ROS 2     | `/scanner/cloud` (PointCloud2)                   |

## Driver-init lifecycle

`start.sh` brings up the atlas bridge process — no ROS spawn at this point. The shared Robonix runtime registers the lifecycle driver, then the provider blocks on heartbeat awaiting `Driver(CMD_INIT, config_json)`.

When `rbnx boot` invokes Init it passes the manifest's `config:` block as JSON. The handler selects the Livox config section for `lidar_model` (`mid360` → `MID360`, `mid360s` → `Mid360s`, `mid360l` → `Mid360l`; env fallback `LIVOX_LIDAR_MODEL`), resolves the host's IP for `Livox/host_net_info` (config override `host_ip:`, env `LIVOX_HOST_IP`, or auto-detect via `ip route get <lidar_ip>`), generates an MID360 config JSON with the right IPs, spawns `ros2 launch livox_ros_driver2 msg_MID360_launch.py` with the appropriate environment (`LIVOX_MID360_CONFIG`, `LIVOX_XFER_FORMAT`), waits for the first PointCloud2 on the configured topic, declares `primitive/lidar/lidar3d` on atlas, and returns ok. Atlas only ever advertises endpoints we've confirmed are publishing.

## Layout

```
mid360_lidar_rbnx/
├── package_manifest.yaml         robonix dev-packaging spec
├── mid360_driver/
│   └── atlas_bridge.py           driver gRPC + lazy Init + livox spawn
├── scripts/
│   ├── build.sh                  colcon build vendored src + rbnx codegen
│   └── start.sh                  source ROS, exec atlas_bridge
├── src/
│   ├── livox_ros_driver2/        VENDORED upstream + our patches
│   └── livox_ros_driver2.patch   diff vs upstream HEAD at vendoring time
└── .gitignore                    excludes rbnx-build/
```

## What we patched on top of upstream

`src/livox_ros_driver2.patch` documents the diff against [Livox-SDK/livox_ros_driver2](https://github.com/Livox-SDK/livox_ros_driver2). The vendored copy already has them applied:

1. `config/MID360_config.json` — host_net_info IPs `192.168.1.5 → .50`, lidar IP `.12 → .161`. Atlas_bridge can override at runtime via the `host_ip` / `lidar_ip` config keys; the JSON file just provides the baseline.
2. `launch_ROS2/msg_MID360_launch.py` — `xfer_format` default `1 → 0` (ROS2 `sensor_msgs/PointCloud2` instead of Livox CustomMsg). It also reads `LIVOX_XFER_FORMAT` / `LIVOX_PUBLISH_FREQ` / `LIVOX_FRAME_ID` from the env so the provider can pass config through. Format `2` is not valid on this ROS2 driver path because it attempts to publish `pcl::PointCloud`.
3. `src/lddc.cpp` — global publisher topic `livox/lidar → scanner/cloud`. `multi_topic=1` keeps publishing per-lidar topics under `livox/lidar_*` unchanged.

## Config (passed via `Driver(CMD_INIT, config_json)`)

```json
{
  "lidar_topic": "/scanner/cloud",
  "lidar_ip": "192.168.1.161",
  "lidar_model": "mid360",
  "host_ip": "",
  "xfer_format": 0,
  "publish_freq": 10.0,
  "frame_id": "livox_frame",
  "sentinel_timeout_s": 30.0
}
```

`lidar_model` defaults to `mid360`; set `mid360s` for a MID-360s unit (device_type 35) and `mid360l` for a MID-360l (device_type 41). `mid360` keeps the upstream object `host_net_info` layout (type-level IP matching, unchanged from previous releases); `mid360s` and `mid360l` emit the array layout matched to an exact `lidar_ip`. `mid360s` requires `Livox-SDK2 >= 1.3.1`; `mid360l` requires `Livox-SDK2` master (no release with `Mid360l` yet). On an older SDK the unknown section is skipped and `DeviceManager::Init` fails with `can not find cmd host ip`.

`host_ip: ""` or `host_ip: auto` triggers auto-detect via `ip route get <lidar_ip>`; if no source address can be resolved, Init fails with an error (it no longer falls back to the packaged JSON). Override only when route resolution can't pick the right interface (e.g. the Jetson has multiple Ethernet ports and the route picks the wrong one).

Note on the pinned `livox_ros_driver2` commit (`6b9356ca` in `scripts/build.sh`): its `src/comm/pub_handler.cpp` has no `kLivoxLidarTypeMid360s` branch yet, so `mid360s`/`mid360l` point clouds fall back to `kLineNumberDefault` for `packet.line_num`. Bumping `UPSTREAM_REV` to a newer driver revision is a separate follow-up; the point cloud still publishes.

## Build / run standalone

```bash
bash scripts/build.sh           # or:  rbnx build -p .
bash scripts/start.sh           # or:  rbnx boot  -p .
# the driver gRPC will sit awaiting Driver(CMD_INIT). For a smoke test
# without rbnx boot, drive it manually with grpcurl or a local Python script.
```

After Init the lidar should appear on:

```bash
ros2 topic hz /scanner/cloud   # ~10 Hz PointCloud2
ros2 topic hz /livox/imu       # ~200 Hz sensor_msgs/Imu (consumed by mid360_imu_rbnx)
```

## Network — host-side prereqs

The lidar's IP is config-driven; the host's IP is not. Whatever the lidar's configured IP is (we ship `192.168.1.161` as default; flash to a different value via Livox Viewer 2 if your network policy dictates), the host's NIC must live on the same /24 subnet (e.g. `192.168.1.50/24` for a `192.168.1.0/24` lidar) and have a route to the lidar IP. How you set that up is host-specific — `nmcli`, `systemd-networkd`, plain `ip addr`, whatever your distro standardises on. The package can't subsume that step because Ethernet IP config is inherently host-state.

## License

This package: MulanPSL-2.0. Vendored `livox_ros_driver2/`: see `src/livox_ros_driver2/LICENSE` (BSD).

## Upstream SDK

Upstream `livox_ros_driver2` source is not vendored in this repository. During `scripts/build.sh`, the build fetches `https://github.com/Livox-SDK/livox_ros_driver2` at pinned commit `6b9356cadf77084619ba406e6a0eb41163b08039` (v1.2.4, compatible with `Livox-SDK2 v1.2.5`) into `rbnx-build/ws/src/livox_ros_driver2` and applies `src/livox_ros_driver2.patch`. For offline builds, set `LIVOX_ROS_DRIVER2_SRC` to a local patched checkout.

### Host dependency: Livox-SDK2

Install `Livox-SDK2` on the host before running `rbnx build` (the command below is the standard MID-360 baseline, `v1.2.5`):

```bash
git clone --depth 1 --branch v1.2.5 https://github.com/Livox-SDK/Livox-SDK2.git /tmp/Livox-SDK2
cmake -S /tmp/Livox-SDK2 -B /tmp/Livox-SDK2/build
cmake --build /tmp/Livox-SDK2/build -j
sudo cmake --install /tmp/Livox-SDK2/build
```

Version support: `v1.2.5` handles the standard MID-360 only; `mid360s` needs `Livox-SDK2 >= v1.3.1` (clone with `--branch v1.3.1`), and `mid360l` needs `master` (clone with `--branch master`). On an SDK that lacks the matching section, `DeviceManager::Init` fails with `can not find cmd host ip`.

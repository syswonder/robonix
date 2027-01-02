# Client Gateway

Client Gateway runs beside a Robonix deployment and provides its Link directory, HTTP panel proxy, capability samples and control forwarding. Robonix Client renders these in Studio, Perception and Control. Atlas supplies provider lifecycle, contract metadata and channels; Gateway owns Links.

## Deployment configuration

Add Client Gateway to your robot deployment manifest (`robonix_manifest.yaml`):

```yaml
service:
  - name: client_gateway
    path: ${ROBONIX_SOURCE_PATH}/services/client_gateway
    config:
      host: 0.0.0.0
      port: 7870
      command_timeout_s: 0.5
```

All accepted fields, types, defaults, and bounds (including `controllers`, `move_limits`, `fixed_links`, `field_display`, and `read_only_contracts`) are defined in [`config.spec`](config.spec).

## Run

Gateway is a regular Robonix service package. Build and start it in a Linux runtime environment that has the deployment's ROS 2 distribution sourced and can reach Atlas and the providers:

```bash
source /path/to/ros/setup.bash
rbnx build -p services/client_gateway
rbnx boot -f path/to/robonix_manifest.yaml
```

The deployment manifest can reference `services/client_gateway` like any other service. Its default package scripts do not select a container, ROS distribution or robot model. Build with the Python interpreter used by the target ROS 2 installation. Set `ROBONIX_GATEWAY_PYTHON=/path/to/ros/python3` when that interpreter is not the default `python3`. The deployment is responsible for supplying ROS 2 and network connectivity.

Gateway listens on port `7870` of every interface by default. Client derives the address from the robot host, so no extra flag is needed:

```bash
robonix-client --robot-host ROBOT_IP
```

Anyone who can reach this port can view the robot's data and drive the chassis listed under `controllers`, so run Gateway on a trusted network. Set `host: 127.0.0.1` in the service config to accept only local connections. The current entry point requires ROS 2 even for gRPC-only use.

To require a token, generate one with `(umask 077; set -C; openssl rand -hex 32 > gateway.token)` and set `ROBONIX_GATEWAY_TOKEN_FILE` to a service-readable copy of that file in both the Gateway and Client backends. Gateway then requires it on every HTTP request and WebSocket handshake. Client sends the token only over HTTPS or to a loopback address, so cross-host use also needs `--gateway-url` with an HTTPS proxy or an SSH tunnel. The proxy must forward Authorization for HTTP and WebSockets. Restart both services after replacing the file, and protect a shared Client UI with its own access control.

## Studio Links

Packages declare their Studio entries under `visualization.links` in their package manifests. During deployment, `rbnx boot` collects those declarations and associates them with the corresponding Atlas providers. Deployment-owned entries can also be added under `fixed_links` in the Gateway service config. Set `provider_id` on a fixed Link to make it follow provider availability. Gateway retains the last confirmed directory while Atlas is unreachable.

Link state (manual entries and enabled/disabled overrides) is stored in memory and resets when the Gateway process exits. Any Client that can reach that Gateway can edit the directory. The deployment network defines who can reach Gateway and Client.

Studio can create, edit and delete manual HTTP Links. Package and deployment Links can be disabled or restored. Changes need to be reapplied after a Gateway restart.

Studio manual Links either open a direct URL or proxy a typed HTTP upstream such as `127.0.0.1:50107` without a named target or panel hostname. Gateway serves a proxied Link through its panel route and Client assigns that Link a dedicated root port.

HTTP pages support Direct and Proxy access. Gateway derives `direct_url` from the registered upstream scheme, port and path; loopback/wildcard hosts use the hostname used to access Gateway. Studio displays that URL without an input box. Derivation does not prove the address is reachable from the browser. Explicit `direct_url` in `fixed_links` handles different exposed ports or hosts. Package aggregation does not propagate that override yet.

Studio lets the operator choose Direct or Proxy per Link; there is no automatic mode. Direct uses the published address as a manual opt-in for browsers that can reach the robot directly. Proxy goes through the Gateway panel path and always works for any browser that reached Gateway. When a Direct page fails to load, Studio shows a notice with a one-click switch back to Proxy.

RTSP Links use MediaMTX and FFmpeg to publish browser WebRTC; VNC Links use a Gateway TCP/WebSocket bridge and Client's noVNC viewer. RTSP requires those binaries on the Gateway host and a reachable WebRTC UDP port (default 8200). A Link with `webrtc_url` uses existing signaling instead of a local publisher. `/api/v1/health` reports MediaMTX readiness and each managed publisher's status. Gateway still serves perception and control if MediaMTX fails to start. The media supervisor retries each failed RTSP publisher independently, and the Studio link directory reports whether its stream is available.

Gateway generates a private credential for the control API of the MediaMTX instance it starts. Only Gateway uses this credential. Anonymous requests from local scripts and Studio Links receive HTTP 401. Studio Links can still proxy other local web services. RTSP publishers and WebRTC viewers need no additional configuration.

Gateway permits up to 128 active, connecting, or unclosed channels at once. If an Atlas disconnect fails, Gateway retries the close and rejects new channels when that limit is reached.

## Perception and Control

The catalog includes subscribable ROS 2/gRPC outputs, read-only queries and server streams, plus bounded movement and ROS 2 velocity controllers. Generic inputs and action calls are not exposed as controls. Discovery does not prove a provider can execute.

Perception supports generic fields and image, depth, point-cloud, scan, grid, pose, odometry, IMU and joint views. Its Rendering menu selects a kind and optional public field paths, such as `{"pose":"robot_pose"}` or `{"$":"frame"}`. Preferences are per browser, Gateway, provider, contract and version. Views share one upstream subscription. Manual rendering applies to subscribable sources; it does not turn RPCs into continuous outputs.

Control provides keyboard and joystick movement, controller selection and speed presets. Perception uses read-only queries where needed. Standard camera/lidar snapshots, scene lists, map mode and gripper/hand info are available by default. Other RPC or server-stream contract IDs must be verified as read-only by the deployment owner and listed in the Gateway service config:

```yaml
read_only_contracts:
  - example/perception/lookup
  - example/perception/stream
```

This setting is an explicit deployment assertion; Gateway cannot inspect an implementation to prove that a listed operation has no side effects. Normal ROS 2/gRPC output subscriptions do not require this list. Gateway locks motion controllers until the deployment explicitly sets their limits. Configure continuous and bounded movement separately by provider ID. Set the lateral limit to zero for a chassis that cannot move sideways.

```yaml
controllers:
  example_base:
    linear_x_max_mps: 0.15
    linear_y_max_mps: 0
    angular_z_max_rad_s: 0.4
move_limits:
  example_base:
    forward_m: 0.10
    rotate_deg: 15
```

Continuous and bounded movement require an `X-Robonix-Control-ID` header (1–128 ASCII letters, digits, `_` or `-`). Client creates one per armed operation and forwards it after checking browser Origin. One operation controls a provider at a time; conflicts return 409. Continuous commands must arrive within `command_timeout_s` (default 0.5 seconds); an independent monitor sends zero velocity on expiry or discovery loss. A failed stop retains ownership until zero is delivered. Provider replacement and shutdown also attempt a stop.

Control ownership is in memory and local to one Gateway. Route a deployment's controls through that Gateway; the robot still needs its own motion watchdog. Bounded steps advertise `cancel_supported: false`. A submitted move with an unknown outcome keeps its provider blocked until its registration is replaced or Gateway restarts. A validated success releases the operation even if closing the channel needs a retry. Zero-velocity requests without a control ID are accepted only for configured controllers that have no owner.

Move requests include `deployment_id` from the catalog and `request_id` in the form `<13-digit Unix milliseconds>-<32 lowercase hexadecimal digits>`. Keep both values, the control ID and the request parameters unchanged when retrying the same request. Gateway replays a confirmed response from memory. It rejects IDs used with different parameters and prevents a second dispatch while the result is pending or unknown. Request timestamps are accepted from five minutes in the past through one minute in the future, relative to Gateway's clock. Restarting Gateway changes the deployment ID and rejects requests issued for the previous process. Client asks the operator to verify any unconfirmed move before arming again.

Source catalog entries report `sample_state` alongside the existing `status`. `never_received` means no sample has arrived, `available` means the default view has a cached sample, `invalid` means the last sample failed validation, projection, or decoding, and `expired` means a previously available sample left the cache. `sample_age_s` is the age in seconds of the cached sample. `last_sample_age_s` reports the age in seconds of the last received sample, including after cache release or a decode failure. Snapshot and binary reads still return cached samples regardless of age. The sample state describes delivery and decoding. For example, a GNSS message reporting no position solution is an available sample.

Optional field presentation hints are configured in Gateway by contract ID and published message field path:

```yaml
field_display:
  demo/primitive/motor/telemetry:
    motor.temperature:
      label: Motor temperature
      unit: "°C"
      chart: line
```

Standard camera snapshots also appear as on-demand Capture views in Perception. Continuous `twist_in` and bounded gRPC `move` both require explicit per-provider limits. Unconfigured controllers reject motion with HTTP 403. Gateway only invokes synchronous read-only queries and configured read-only server streams. Providers declaring status or cancel companions appear as unsupported.

## Map coordinate transforms

Gateway subscribes to ROS TF through `tf2_ros` and provides timestamped lookups at `GET /api/v1/transforms?source_frame=...&target_frame=...&sec=...&nanosec=...`. The ROS runtime must provide `tf2_ros`; dynamic TF history is kept for 60 seconds. A missing frame, invalid timestamp or unavailable historical transform returns an error. Gateway does not substitute the latest transform for a requested timestamp. This process subscribes to TF independently of the existing perception sources.

## Documentation

See [config.spec](config.spec) for configuration fields and [config.py](client_gateway/config.py) for defaults and validation.

## Development checks

After building the package, install pytest in its Python environment. From this package directory:

```bash
PYTHONPATH=../../pylib/robonix-api:rbnx-build/codegen/proto_gen:rbnx-build/codegen/robonix_mcp_types \
  rbnx-build/runtime-venv/bin/python -m pytest -q tests
```

Client build and browser commands are in its `CONTRIBUTING.md`.

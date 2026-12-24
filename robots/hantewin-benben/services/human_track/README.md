# service-human-track

Robonix service that turns the robot to face the tracked person. A YOLO person detector finds people, a single-target tracker acquires the largest (nearest) box when no target is locked and keeps following that person afterward, and a proportional controller publishes `geometry_msgs/Twist` with **only** `angular.z` non-zero so the target's center drifts to the image center. Linear velocity is always zero — this service turns in place; it does **not** move forward or keep a distance.

Algorithm (from `/usr/src/data/yolo`):

```
RGB frame → YOLO person detection → no target: acquire largest box
         → has target: follow nearest box in window → EMA-smoothed center_x
         → angular_z = -gain·(center_x - w/2)/(w/2)
```

## Inputs / outputs (Atlas-resolved, not hardcoded)

| role    | contract                             | type                  | default topic                 |
| ------- | ------------------------------------ | --------------------- | ----------------------------- |
| image   | `robonix/primitive/camera/rgb`       | `sensor_msgs/Image`   | — (from camera primitive)     |
| relay   | internal (`track_cmd_vel_topic`)     | `geometry_msgs/Twist` | `/track_cmd_vel`              |
| chassis | `robonix/primitive/chassis/twist_in` | `geometry_msgs/Twist` | `/cmd_vel`                    |
| odom    | `robonix/primitive/chassis/odom`     | `nav_msgs/Odometry`   | optional (open-loop fallback) |

The C++ process subscribes to the RGB topic directly and publishes Twist to `/track_cmd_vel`. The Python bridge subscribes to `/track_cmd_vel` and forwards `angular.z` to the real chassis `cmd_vel`, keeping robonix lifecycle / Atlas interaction in Python.

## Architecture

```
Python (atlas_bridge.py)                 C++ process (rbnx-build/bin/human_track_node)
  Driver INIT/SHUTDOWN, Track gRPC/MCP     rclcpp RGB subscriber (sensor_msgs/Image)
  Atlas discovery (rgb, twist_in)          TensorRT FP16 YOLO11 person detector
  spawn + supervise C++ process   <--->    single-target tracker + turn controller
  subscribe /track_cmd_vel  <------------  publish Twist to /track_cmd_vel
  publish real /cmd_vel                    stdin/stdout JSON enable/disable/status
```

`disable` makes the C++ node skip image conversion/inference entirely (no per-frame Twist), and it publishes one zero Twist on the transition.

Control loop:

- Twist commands are published at a fixed `control_hz` (default 50 Hz) while enabled, independent of the camera/detection rate.
- The visual error gives an angular-velocity reference; when odom is available an inner PI loop + anti-windup makes measured `odom.twist.angular.z` track it, absorbing chassis start delay, deadzone and slip.
- When the visual error enters the deadband the node actively brakes until measured `|odom.angular.z| <= stop_omega` for `settle_cycles` ticks (event-driven stop, no fixed T_start/T_stop constants). Without odom it falls back to open-loop `cmd = wz_ref`.
- The published angular command is smoothed with a first-order low-pass (`cmd_tau_s`, default 0.10 s) so target changes and timeout-to-zero transitions do not jump. Malformed frames or transient detect failures are ignored (the previous target is held, no sudden zero); a continuous gap longer than `target_timeout_s` triggers the timeout and the smoothed ramp-down. `disable`/shutdown still publish zero immediately.

## Directory layout

```
service-human-track/
├── capabilities/
│   ├── driver.v1.toml                 # robonix/service/human_track/driver
│   ├── track.v1.toml                  # robonix/service/human_track/track
│   └── lib/human_track/srv/Track.srv  # track contract IDL
├── config/
│   └── human_track.example.yaml
├── config.spec                        # instance config contract
├── cpp/                               # standalone C++ node (ROS2 + TensorRT)
│   ├── CMakeLists.txt
│   └── src/{main,detector,tracker,controller}.{cpp,hpp}
├── human_track/                       # Python package (lifecycle/bridge)
│   ├── atlas_bridge.py                # Driver lifecycle + track + relay
│   ├── __init__.py
│   └── __main__.py
├── scripts/{build,start,stop}.sh
├── scripts/export_onnx.py             # .pt → FP16 ONNX (isolated venv)
├── package_manifest.yaml
├── weights/yolo11n.pt                 # official pretrained weights
├── rbnx-build/bin/human_track_node    # build output (generated)
├── weights/yolo11n.fp16.engine        # TensorRT engine (generated on this Jetson)
└── CAPABILITY.md
```

## Build / start / stop

```bash
cd services/service-human-track
bash scripts/build.sh      # codegen + ONNX/engine export + compile C++ node
bash scripts/start.sh      # source /opt/ros/jazzy + launch Python atlas bridge
bash scripts/stop.sh
python3 tests/test_pipeline.py   # offline validation (no atlas/robot/camera needed)

# optional: detection throughput benchmark over random images (one JSON line per frame, includes total_ms)
rbnx-build/bin/human_track_node --engine weights/yolo11n.fp16.engine \
  --bench-dir /path/to/images --bench-seconds 120 --bench-seed 0
```

`start.sh` uses `python3` by default; override with `HUMAN_TRACK_PYTHON=/path/to/python`.

`build.sh`:

1. Runs `rbnx codegen --mcp` (warns and continues if `rbnx` is not in PATH; pre-generated bindings must then exist under `rbnx-build/codegen/`).
2. If `weights/yolo11n.onnx` is missing or older than `weights/yolo11n.pt`: creates a package-local venv `rbnx-build/export-venv` (`--system-site-packages`) and installs only `onnx==1.17.0` inside it — the system Python / `~/.local` / `~/.config` are not modified. Ultralytics settings are redirected to `rbnx-build/ultralytics-config` and auto-install is disabled. When a ready ONNX is shipped, this whole export step is skipped.
3. Exports `weights/yolo11n.pt` → FP16 ONNX (`scripts/export_onnx.py`) and builds `weights/yolo11n.fp16.engine` with the host `trtexec` (TensorRT 11 strongly-typed network: precision follows the ONNX tensor dtype).
4. Compiles `cpp/` into `rbnx-build/bin/human_track_node` and runs an offline `bus.jpg` sanity check.

Engine files are GPU/TensorRT-version specific; rebuild them on the target Jetson rather than copying an `.engine` from another machine.

## Third-party deployment

### Runtime requirements

| Component     | Requirement                                                                                                                                                                        | Tested here            |
| ------------- | ---------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ---------------------- |
| OS / arch     | Ubuntu 24.04 (`noble`), aarch64 for Jetson build                                                                                                                                   | Ubuntu 24.04 aarch64   |
| GPU           | NVIDIA GPU with CUDA + TensorRT runtime libraries                                                                                                                                  | Jetson Thor, CUDA 13.2 |
| TensorRT      | Runtime `libnvinfer.so` matching the engine                                                                                                                                        | 11.1.0.106             |
| ROS 2         | Jazzy: `rclcpp`, `rclpy`, `sensor_msgs`, `geometry_msgs`, `nav_msgs` (`ros-jazzy-ros-base`)                                                                                        | Jazzy                  |
| Python bridge | Python 3.12 + `robonix_api` (from robonix source `pylib/robonix-api`; resolved via `rbnx path robonix-api` or `ROBONIX_SOURCE_PATH`) + generated bindings in `rbnx-build/codegen/` | Python 3.12.3          |
| Robonix       | `rbnx` + atlas/executor; camera provider declaring `robonix/primitive/camera/rgb`, chassis provider declaring `robonix/primitive/chassis/twist_in`                                 | —                      |
| Model files   | `weights/yolo11n.pt`, `weights/yolo11n.fp16.engine`                                                                                                                                | YOLO11n                |

The Python bridge does **not** need torch/ultralytics/cv2/numpy at runtime; the C++ node only needs ROS 2 rclcpp, CUDA runtime and TensorRT runtime.

### Build requirements

| Component                                      | Requirement                                                                                                      | Tested here                       |
| ---------------------------------------------- | ---------------------------------------------------------------------------------------------------------------- | --------------------------------- |
| C++ toolchain                                  | C++17 compiler, CMake ≥ 3.16                                                                                     | g++ 13.3, CMake 3.28.3            |
| OpenCV                                         | `libopencv-dev` with core/imgproc/imgcodecs/dnn                                                                  | 4.8.0                             |
| CUDA dev                                       | `cuda_runtime.h`, `cuda_fp16.h`, `libcudart`                                                                     | CUDA 13.2                         |
| TensorRT dev                                   | `NvInfer.h`, `libnvinfer` (`libnvinfer-dev`, `libnvinfer-headers-dev`) and `trtexec` (`libnvinfer-bin`)          | 11.1.0.106                        |
| ONNX export (only if ONNX must be regenerated) | `python3-venv`; system Python with `torch`, `ultralytics`, `cv2`, `numpy`; isolated venv installs `onnx==1.17.0` | torch 2.11.0, ultralytics 8.4.115 |
| Codegen (only if bindings are not shipped)     | `rbnx` CLI + robonix source                                                                                      | —                                 |

CMake auto-detects CUDA and TensorRT. For non-standard installations pass `-DCUDA_HOME=/path/to/cuda` / `-DTENSORRT_ROOT=/path/to/tensorrt` (or set the `CUDA_HOME` / `TENSORRT_ROOT` environment variables).

### Compiling / running the C++ node standalone

```bash
source /opt/ros/jazzy/setup.bash
cmake -S cpp -B rbnx-build/cpp-build -DCMAKE_BUILD_TYPE=Release
cmake --build rbnx-build/cpp-build -j"$(nproc)"
cmake --install rbnx-build/cpp-build --prefix rbnx-build

# standalone ROS 2 node (engine path required; stdin/stdout JSON control:
# {"cmd":"enable|disable|status|quit"})
rbnx-build/bin/human_track_node \
  --rgb-topic /camera_435i/color/image_raw \
  --out-topic /track_cmd_vel \
  --engine weights/yolo11n.fp16.engine \
  --conf 0.25
```

It also has offline modes that do not create a ROS node: `--test-image <path>` (print detections JSON) and `--bench-dir <dir> --bench-seconds 120` (throughput/jitter benchmark).

### Offline / air-gapped packaging

`weights/` and `rbnx-build/` are listed in `.gitignore`, so a plain git clone does **not** contain the weights, engine, binary or generated codegen output. To hand the service to a third party:

1. **Export ONNX once** on a build host that has torch + ultralytics (GPU needed for FP16):
   ```bash
   bash scripts/build.sh    # or:
   rbnx-build/export-venv/bin/python scripts/export_onnx.py \
     --weights weights/yolo11n.pt --output weights/yolo11n.onnx
   ```
   Ship `weights/yolo11n.pt` + `weights/yolo11n.onnx`.
2. **Ship generated bindings / engine if needed**: on systems without `rbnx`/robonix source, also ship `rbnx-build/codegen/` (the Python bridge imports `human_track_pb2`, `robonix_contracts_pb2_grpc`, `human_track_mcp` from it). A `.fp16.engine` can be shipped only to an identical GPU architecture + TRT version; otherwise rebuild it on target.
3. **On the target** source ROS 2 Jazzy and run `bash scripts/build.sh`: with an up-to-date ONNX it skips the torch/ultralytics export, runs `trtexec` to build the engine, compiles the C++ node with CMake and runs the `bus.jpg` sanity check. Only `trtexec` + the C++ toolchain are needed (no torch/ultralytics).
4. **Start** through robonix (`rbnx boot` / `rbnx start`) or `bash scripts/start.sh`; provide `robonix_api` via `rbnx path robonix-api` / `ROBONIX_SOURCE_PATH`, and configure `provider_ids` / `engine` as shown below.

## Deploy integration

Add a `service:` entry to `robonix_manifest.yaml`. The provider id defaults to `human_track` and the namespace is `robonix/service/human_track`.

```yaml
service:
  - name: human_track
    path: ./services/service-human-track
    config:
      provider_ids:
        rgb: realsense_camera
        cmd_vel: benben_chassis
        odom: benben_chassis      # optional: used for odom inner loop / braking stop
      engine: weights/yolo11n.fp16.engine   # generated by build.sh (relative to package root)
      track_cmd_vel_topic: /track_cmd_vel   # relay topic
      imgsz: 640
      conf: 0.25
      iou: 0.45
      control_hz: 50.0          # fixed Twist publish rate
      inner_kp: 1.0             # odom angular-velocity inner loop P
      inner_ki: 1.5             # odom angular-velocity inner loop I
      integral_limit: 0.5       # inner loop integral clamp
      brake_gain: 1.0           # active braking gain on odom angular velocity when centered
      stop_omega: 0.02          # |odom.angular.z| below this is considered stopped
      settle_cycles: 3          # consecutive settled ticks
      cmd_tau_s: 0.10           # first-order low-pass time constant for output angular.z (0=off)
      odom_timeout_s: 0.5       # fall back to open loop when odom times out
      search_ratio: 0.3    # search half-window after lock (x image width)
      alpha: 0.3           # EMA smoothing factor for center x
      lose_frames: 5       # consecutive lost frames before re-acquiring largest box
      angular_gain: 1.5
      max_angular_z: 0.6
      deadband: 0.05
      invert_turn: false   # set true if it turns the wrong way
      enabled_on_init: true
```

`provider_ids.rgb` must name a provider that declares `robonix/primitive/camera/rgb` (the `realsense_camera` primitive). `provider_ids.cmd_vel` names the provider that declares `robonix/primitive/chassis/twist_in` (the `benben_chassis` primitive); if the chassis is absent or offline the service falls back to `/cmd_vel`.

Every field is optional except `provider_ids` (see `config.spec`).

## Runtime control (track capability)

```
track enable    # start following (idempotent)
track disable   # stop and hold zero angular velocity
track status    # {enabled, active, has_target, center_x_px, angular_z, status}
```

`status` is `following` (enabled + person in view), `searching` (enabled + no person), `disabled`, or `not_initialized`.

## Safety

Rotation-only, open-loop in place. No obstacle avoidance, no distance keeping, no navigation. Gate it behind a higher-level policy that decides when it is safe to turn.

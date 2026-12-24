# Orbbec RGB-D camera

`robonix.primitive.orbbec.camera` runs one external ROS 2 camera driver per instance. DaBai DCW, Gemini 330 series and Gemini 2L share one external SDK installation. All three configurations passed source checks and simulated deployment. Hardware acceptance is pending. Gemini 215, direct Python USB acquisition and remote MJPEG require separate validation or adapters.

## Orbbec ROS 2 wrapper compatibility

The primitive supports color stream detection with Orbbec ROS 2 wrapper **1.5.12** and **2.10.7**. For a new installation, use the pinned 1.5.12 build below. The 2.10.7 log format was verified with logs from ROS 2 Humble and libOrbbecSDK 2.10.6. Check launch arguments and device support before switching an existing deployment to 2.10.7.

## Install the external driver once

Use a clean shell with ROS 2 Humble or Jazzy, colcon, ROS image transport, cv_bridge, tf2_ros and the [wrapper dependencies](https://github.com/orbbec/OrbbecSDK_ROS2/blob/10e07e6d706bacca35031be1746d1f5d12a5085e/README.MD#installation-instructions). Have the host administrator provision missing system dependencies and camera permissions.

Use a fresh workspace outside Robonix. The [official Orbbec ROS 2 wrapper](https://github.com/orbbec/OrbbecSDK_ROS2/tree/10e07e6d706bacca35031be1746d1f5d12a5085e) at this commit contains ROS package 1.5.12 and the [native SDK libraries](https://github.com/orbbec/OrbbecSDK_ROS2/tree/10e07e6d706bacca35031be1746d1f5d12a5085e/orbbec_camera/SDK/lib) for libOrbbecSDK 1.10.22. All three models use this checkout without patches.

```bash
export RBNX_ROS_SETUP=/opt/ros/humble/setup.bash  # adjust for your ROS distro
source "$RBNX_ROS_SETUP"
mkdir -p "$HOME/orbbec_ws/src"
cd "$HOME/orbbec_ws"
git init -q src/OrbbecSDK_ROS2
git -C src/OrbbecSDK_ROS2 fetch --depth 1 https://github.com/orbbec/OrbbecSDK_ROS2.git 10e07e6d706bacca35031be1746d1f5d12a5085e
git -C src/OrbbecSDK_ROS2 checkout --detach FETCH_HEAD
unset BUILDING_PACKAGE
colcon build --base-paths src --packages-select orbbec_camera_msgs orbbec_camera orbbec_description \
  --cmake-args -DBUILD_TESTING=OFF -DCMAKE_BUILD_TYPE=Release
export ORBBEC_ROS_SETUP="$PWD/install/local_setup.bash"
source "$ORBBEC_ROS_SETUP"
ros2 pkg prefix orbbec_camera
ros2 launch orbbec_camera dabai_dcw.launch.py --show-args
ros2 launch orbbec_camera gemini_330_series.launch.py --show-args
ros2 pkg executables orbbec_camera | grep -w orbbec_camera_node
```

Check that the prefix belongs to this workspace. Export both setup paths in the deployment shell. The primitive checks DCW and Gemini 330 launch arguments on activation. The pinned [Gemini 2L launch file](https://github.com/orbbec/OrbbecSDK_ROS2/blob/10e07e6d706bacca35031be1746d1f5d12a5085e/orbbec_camera/launch/gemini2L.launch.py) omits `time_domain`. For 2L the primitive runs the package's `orbbec_camera_node` executable with `time_domain=system` to request Unix acquisition timestamps. Check the driver time domain and frame stamps on hardware. Keep the driver's INFO logs enabled. The serial and active color mode come from those logs.

## Configure the deployment

Set `camera_model` explicitly on every instance. Missing or unknown models fail initialization. Remove `launch_file` from old manifests. Initialization rejects that key even when the model matches. The pinned driver groups Gemini 335, 335L, 336 and 336L under `gemini330_series`. Gemini 2L uses `gemini2l` (also accepts the older spelling `gemini2L`).

| Required camera_model | Default color      | Default depth      |
| --------------------- | ------------------ | ------------------ |
| `dabai_dcw`           | 640×480 at 10 fps  | 640×400 at 10 fps  |
| `gemini330_series`    | 640×480 at 15 fps  | 640×480 at 15 fps  |
| `gemini2l`            | 1280×800 at 30 fps | 1280×800 at 30 fps |

### Single camera

Add this entry to the `primitive` list in your `robonix_manifest.yaml`. Set `camera_model` to match your device. With one camera connected, you can omit both device selectors.

```yaml
primitive:
  - name: front_camera
    path: ${ROBONIX_SOURCE_PATH}/primitives/camera/orbbec
    config:
      camera_model: gemini2l
      camera_name: front
```

Use `name` as the provider ID when configuring a consumer. The `camera_name` sets the ROS namespace and default optical frame. In this example the color topic is `/front/color/image_raw` and the frame is `front_color_optical_frame`.

RGB is required and depth registration is enabled by default. To override the stream defaults, add `color_profile` and `depth_profile` under `config`. Choose modes supported by your device and verify the aligned depth dimensions and optical frame before using RGB-D.

### Multiple cameras

Use distinct instance names, ROS namespaces and selectors for multiple cameras. With all cameras idle, use `ros2 run orbbec_camera list_devices_node` to find the serial or USB UID. Set the environment variables below to different devices before using this two-camera example.

```yaml
primitive:
  - name: front_camera
    path: ${ROBONIX_SOURCE_PATH}/primitives/camera/orbbec
    config:
      camera_name: front
      camera_model: dabai_dcw
      usb_port: "${FRONT_USB_UID}"
      depth_registration: true
  - name: wrist_camera
    path: ${ROBONIX_SOURCE_PATH}/primitives/camera/orbbec
    config:
      camera_name: wrist
      camera_model: gemini330_series
      serial_number: "${WRIST_SERIAL}"
      device_preset: Default
      base_frame: wrist_link
```

Configure each consumer to use the same provider ID for its images and intrinsics. Use one selector per camera. A serial takes precedence if both are present. Leave `device_num` unset. The [upstream selector](https://github.com/orbbec/OrbbecSDK_ROS2/blob/10e07e6d706bacca35031be1746d1f5d12a5085e/orbbec_camera/src/ob_camera_node_driver.cpp#L276-L291) opens the first device when the count is 1, so Robonix passes 2 whenever a selector is set, even for a single camera. Explicit counts must be at least 2 with a selector and exactly 1 without one. Only Gemini 330 accepts `device_preset`. DCW rejects IMU settings.

### Stream settings and calibration

[config.spec](config.spec) lists defaults and topic overrides. Individual settings override only the specified values. A complete profile such as `color_profile: 1280x720x30` or `depth_profile: 640x480x30` takes precedence over all three settings for that stream. Disable depth with `enable_depth: false` or a zero depth dimension or rate.

Set `base_frame` to the parent frame of the camera mount. It defaults to `base_link`. Supply the calibrated transform to the optical frame through TF. If your optical frame uses a different name, set `cam_frame` to match the color image header.

For initial setup, leave `expected_camera_key` empty and read `calibration_revision` from a successful `capture` response. Verify the device and stream settings against your calibration before saving that fingerprint as `expected_camera_key`.

The primitive maps short format names from wrapper 2.10.7 (for example, `MJPG`) to their 1.5.12 equivalents (`OB_FORMAT_MJPG`). This preserves the fingerprint when only the format spelling changes.

## Interfaces

The implicit `robonix/lifecycle/driver` handles initialization, activation, deactivation and shutdown over gRPC. The following names share the prefix `robonix/primitive/camera/`.

- ROS 2 `rgb` and `depth` expose raw color and 16UC1 millimetres. Only enabled streams are declared. Read raw topics with best-effort QoS.
- ROS 2 `intrinsics` relays raw color CameraInfo. The compatibility topic `camera_info` points to its source. The latched `extrinsics` transform maps optical coordinates into the configured static parent frame in metres. Missing TF leaves the topic empty. For moving mounts use a fixed local parent and resolve the remaining chain through TF.
- MCP `snapshot` and `depth_snapshot` return GetCameraImage responses with JPEG bytes in `image.data`. Depth preview loses distance precision. Disabled depth returns a tool error.
- MCP `capture` returns Capture fields directly. Set `require_depth` to request registered axial 32FC1 metres. Invalid depths are zero. The full-resolution RGB8 image and depth use the same rectified color geometry, K and Unix acquisition stamp. Depth uses nearest-neighbour resampling. Missing registration, incompatible geometry or skew above 30 ms by default returns `ok=false`. Set `timestamp_uncertainty_s` from clock measurements. The reported bound adds observed skew.

For clients migrating from `calibrated_snapshot`, call `capture` with `require_depth: false`. Check `ok`, compare `calibration_revision` with the expected camera key and read `images.rgb` and its header. Encode RGB8 locally if you need JPEG.

## Build and verify

From the Robonix root, use a ROS-compatible Python 3.10+ virtual environment with access to system ROS modules. Run only a camera deployment for bench tests.

The software tests used Python 3.12.3, rbnx 1.1.0, robonix-api 1.1.0, PyYAML 6.0.5, NumPy 2.5.5, Pillow 13.0.0, opencv-python-headless 5.1.0.95 and pytest 9.2.0. Use versions compatible with your ROS Python environment. The local API package supplies PyYAML and the code generation dependencies.

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
git submodule update --init --recursive -- capabilities/lib
rbnx setup "$ROBONIX_SOURCE_PATH"
python3 -m pip install './pylib/robonix-api[codegen]' numpy Pillow opencv-python-headless pytest
export RBNX_CODEGEN_PYTHON="$(command -v python3)"
pkg=primitives/camera/orbbec
rbnx build -p "$pkg"
(cd "$pkg" && python3 -m pytest -q tests)
export CAMERA_MANIFEST=/path/to/camera-only/robonix_manifest.yaml
rbnx build -f "$CAMERA_MANIFEST"
rbnx boot -f "$CAMERA_MANIFEST" -v
```

Run `rbnx caps -v` against the deployment Atlas and check `ros2 topic hz /front/color/image_raw`. Stop with Ctrl-C. Activation waits for color, CameraInfo, device identity and any enabled depth. Check USB ownership, clock settings, stream profiles and optical frame names on timeout. A changed camera key requires checking the device and calibration. A stalled stream restarts its own process group after the configured delay. The watchdog never resets the USB bus.

## Add a camera model

Open a PR against the shared driver in `primitives/camera/orbbec/`. Include SDK compatibility, stream defaults, startup logic, tests and a deployment example. Keep launch code in the shared driver and deployment-specific settings in the manifest.

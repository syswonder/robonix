# robonix.primitive.generic.uvc.camera

A [Robonix](https://github.com/syswonder/robonix) primitive for any USB camera that speaks UVC (USB Video Class), read through Linux V4L2. It provides the standard colour-camera contracts, so skills and services that consume `robonix/primitive/camera/*` work with a plain webcam.

**The camera is open only while someone uses it.** The device is opened when the image topic gets its first subscriber or a snapshot is requested, and closed again after `idle_close_s` seconds with neither. While closed, no frame is captured and the camera's activity LED is off. This is a privacy property you can explain to the people around the robot, and it also saves power and USB bandwidth.

Scope: colour only. No depth, and no intrinsics / extrinsics are declared (an uncalibrated webcam has none to offer).

## Contracts

| Contract                            | Mode        | Transport                                  | Payload                                             |
| ----------------------------------- | ----------- | ------------------------------------------ | --------------------------------------------------- |
| `robonix/primitive/camera/rgb`      | `topic_out` | ROS 2 topic (`topic` key), best-effort QoS | `sensor_msgs/Image`, `rgb8`                         |
| `robonix/primitive/camera/snapshot` | `rpc`       | gRPC                                       | `GetCameraImage` -> one `sensor_msgs/Image`, `rgb8` |

Both are standard Robonix contracts; the package defines none of its own. The lifecycle Driver is the shared `robonix/lifecycle/driver`.

Image fields: `encoding = "rgb8"`, `step = width * 3`, `is_bigendian = 0`, `header.frame_id` from config, `header.stamp` = capture wall time.

A snapshot that cannot get a frame fails with gRPC status `UNAVAILABLE` and the reason in the status details (for example `device /dev/video0 not found (unplugged?)`); the same reason is logged. A snapshot is refused while the primitive is not `ACTIVE`.

## Behaviour

- **Startup never touches the device.** A missing camera does not stop the primitive from reaching `ACTIVE`.
- **Missing, busy or unplugged device:** the stream keeps running without frames and retries the open every `reopen_interval_s`; a snapshot tries once immediately and fails with the reason. When the device comes back (for example after a replug), the next subscriber tick or snapshot opens it. The reason is logged once per change, not on every retry.
- **Pixel format:** MJPG is requested first (low USB 2.0 bandwidth at higher resolutions); if the camera does not accept it, YUYV. Frames are converted to `rgb8`. If the camera picks a different size than requested, the actual size is published.
- **Warm-up:** `warmup_frames` frames are dropped after each open so auto-exposure can settle.

## Install and build

Requirements on the robot / test host:

- Linux with V4L2 (`/dev/video*`); the user in group `video`
- ROS 2 at `/opt/ros/$ROS_DISTRO` (default `humble`; the venv must use the Python that ROS 2's `rclpy` was built for, see `UVC_CAMERA_PYTHON` in `scripts/build.sh`)
- [`uv`](https://docs.astral.sh/uv/) and `rbnx` (Robonix CLI) on `PATH`

Python dependencies go into the package's own venv (`rbnx-build/venv`), never into the system Python:

- `robonix-api[codegen]` - provider runtime and `rbnx codegen` support. It must match the Atlas you register with, so `build.sh` installs the copy from your Robonix source tree (`rbnx path robonix-api`, or `ROBONIX_API_PATH`). The PyPI release `0.1.0rc1` is only a fallback: it predates the shared `robonix/lifecycle/driver` and current Atlas rejects its Driver registration.
- `opencv-python-headless` - V4L2 capture, MJPG decode and colour conversion. OpenCV is used instead of hand-written V4L2 ioctls because MJPG needs a JPEG decoder anyway; the wheel brings decoder, conversion and buffer handling for x86_64 and aarch64 (Jetson) in one dependency.

`rbnx build` runs `scripts/build.sh` (venv, `uv sync --frozen`, `rbnx codegen`, import check). `rbnx` starts the package with `scripts/start.sh`. Add it to the `primitive:` section of a deployment manifest by `path:`; the nested `config:` block reaches the package through Driver(CMD_INIT). `name` is the provider id (default `uvc_camera`):

```yaml
primitive:
  - name: uvc_camera
    path: ./primitive-generic-uvc-camera-rbnx
    config:
      device: /dev/v4l/by-id/usb-Generic_USB_Camera-video-index0
      width: 640
      height: 480
      fps: 15
      frame_id: front_camera_optical_frame
```

Find the stable path of your camera with `ls -l /dev/v4l/by-id/`. Prefer it over `/dev/videoN`: the number can change when the camera is replugged or another camera is added.

## Configuration

All keys are optional; the table in `uvc_camera/config.py` is the single source of these defaults and bounds.

| Key                 | Default                       | Allowed        | Meaning                                                                                 |
| ------------------- | ----------------------------- | -------------- | --------------------------------------------------------------------------------------- |
| `device`            | `/dev/video0`                 | non-empty path | V4L2 device; prefer `/dev/v4l/by-id/...`                                                |
| `backend`           | `v4l2`                        | `v4l2`, `fake` | `fake` = scrolling colour bars, no hardware                                             |
| `width`             | 640                           | >= 16          | requested width (px)                                                                    |
| `height`            | 480                           | >= 16          | requested height (px)                                                                   |
| `fps`               | 15                            | >= 1           | requested frame rate; also paces the fake backend                                       |
| `frame_id`          | `camera_optical_frame`        | non-empty      | `header.frame_id` of every image                                                        |
| `topic`             | `/uvc_camera/color/image_raw` | non-empty      | ROS 2 topic for `camera/rgb`                                                            |
| `idle_close_s`      | 5.0                           | >= 0           | close after this long with no subscriber or snapshot; 0 = close on the first idle check |
| `reopen_interval_s` | 2.0                           | >= 0.1         | gap between open attempts while streaming to a missing device                           |
| `warmup_frames`     | 3                             | >= 0           | frames dropped after each open                                                          |

Fixed values that are not config keys:

| Value          | Where                        | Meaning                                                                                                  |
| -------------- | ---------------------------- | -------------------------------------------------------------------------------------------------------- |
| 0.2 s          | `node.IDLE_POLL_S`           | subscriber check period while nobody watches; with `idle_close_s` this bounds how late the device closes |
| 2.0 s          | `node.THREAD_JOIN_S`         | wait for the stream thread on deactivate                                                                 |
| MJPG, YUYV     | `backends.PREFERRED_FORMATS` | format preference                                                                                        |
| OpenCV default | OpenCV V4L2 backend          | timeout of one blocking frame read                                                                       |

Unknown keys are logged and ignored; a wrong type or out-of-range value fails `on_init` with the reason.

## Tests

The unit tests use fakes for the camera, `cv2`, the Robonix primitive, the publisher and the gRPC context. They run on macOS or Linux without a camera, V4L2, ROS 2 or Robonix:

```bash
uv run --only-group test pytest -q
```

## Coverage

Verification level per cell: **fake-tested** = covered by the unit tests with fake devices; **VM: built + fake-backend boot** = `rbnx build` and `rbnx boot` on an aarch64 Ubuntu 22.04 / ROS 2 Humble virtual machine with `backend: fake` (logs: `rbnx-boot/logs/uvc_camera.log` in the deployment directory); **not verified on hardware** = no real camera or robot run yet.

| Behaviour                                                          | Unit tests (fakes)       | aarch64 / Humble VM                                                                 | Real UVC camera          |
| ------------------------------------------------------------------ | ------------------------ | ----------------------------------------------------------------------------------- | ------------------------ |
| Open only with a subscriber; close after `idle_close_s`            | fake-tested              | VM: built + fake-backend boot (opened on subscribe, closed 5.1 s after unsubscribe) | not verified on hardware |
| Snapshot opens a closed device, closes after idle                  | fake-tested              | VM: built + fake-backend boot (closed 5.0 s after the snapshot)                     | not verified on hardware |
| Snapshot reply: width, height, `rgb8`, step, frame_id, stamp       | fake-tested              | VM: built + fake-backend boot (640x480, rgb8, step 1920, 921600 bytes)              | not verified on hardware |
| Missing / busy device: no crash, snapshot fails with reason        | fake-tested              | -                                                                                   | not verified on hardware |
| Unplug while streaming, recover after replug                       | fake-tested              | -                                                                                   | not verified on hardware |
| MJPG preferred, YUYV fallback, BGR->RGB                            | fake-tested (fake `cv2`) | -                                                                                   | not verified on hardware |
| `/dev/v4l/by-id` symlink resolved                                  | fake-tested              | -                                                                                   | not verified on hardware |
| `rbnx build`: venv, codegen (`camera_pb2.GetCameraImage_Response`) | -                        | VM: built + fake-backend boot                                                       | not verified on hardware |
| Registration with Atlas, both contracts `ACTIVE` under `rbnx boot` | -                        | VM: built + fake-backend boot                                                       | not verified on hardware |
| ROS 2 publish of `sensor_msgs/Image` (`rclpy` from the host ROS 2) | -                        | VM: built + fake-backend boot (about 9.5 Hz at 640x480 with `fps: 15`)              | not verified on hardware |
| gRPC snapshot over the wire through Atlas                          | -                        | VM: built + fake-backend boot                                                       | not verified on hardware |

## Layout

| Path                                   | What                                           |
| -------------------------------------- | ---------------------------------------------- |
| `package_manifest.yaml`                | Robonix package manifest                       |
| `scripts/build.sh`, `scripts/start.sh` | build and start hooks run by `rbnx`            |
| `uvc_camera/config.py`                 | config keys, defaults, bounds                  |
| `uvc_camera/backends.py`               | V4L2 (OpenCV) and fake backends                |
| `uvc_camera/manager.py`                | on-demand open / idle close / retry policy     |
| `uvc_camera/frames.py`                 | frame type and `sensor_msgs/Image` filler      |
| `uvc_camera/node.py`                   | Robonix wiring: lifecycle, topic, snapshot RPC |
| `tests/`                               | unit tests with fakes                          |

## License

Apache-2.0

# V4L2 camera primitive

_[Chinese](./README_zh.md)_

`robonix.primitive.v4l2` — Robonix camera primitive for Linux V4L2 video devices. It returns colour JPEG snapshots through the standard camera contract and supports two kinds of camera: a mono camera, or a side-by-side stereo camera with one eye selected. It is OpenCV based, with **no ROS backend**, no depth and no intrinsics.

## Capabilities

| Contract                            | Transport | What it does                                                         |
| ----------------------------------- | --------- | -------------------------------------------------------------------- |
| `robonix/primitive/camera/snapshot` | gRPC      | return a fresh frame as a `sensor_msgs/Image` with `encoding="jpeg"` |

## Camera modes

- **Mono** (`stereo: false`): a single-lens USB camera. The device is opened at the configured `width` and the frame is returned whole.
- **Stereo** (`stereo: true`, the default): a stereo camera that delivers both eyes side by side in one frame. The device is opened at twice `width`, and `eye` selects the left or right half.

Frames are drained continuously in a background thread; `snapshot` returns the latest one. The header stamp is the host receive time, **not** the hardware exposure time. The `frame_id` comes from the config and must name a frame of the robot URDF. Which physical side `left` / `right` maps to must be verified on the bench.

## Deployment

A mono camera:

```yaml
primitive:
  - name: usb_camera
    path: ${ROBONIX_SOURCE_PATH}/primitives/camera/v4l2
    config:
      stereo: false
      device: auto
      frame_id: camera
```

A stereo camera, left eye:

```yaml
primitive:
  - name: head_camera
    path: ${ROBONIX_SOURCE_PATH}/primitives/camera/v4l2
    config:
      stereo: true
      eye: left
      frame_id: camera
```

`ROBONIX_SOURCE_PATH` is the Robonix source root on the robot. `name` is the provider ID that callers address; it replaces the ID written in the code.

## Configuration

Fields, units, defaults and failure conditions are in `config.spec`. The essentials:

- `device` (default `auto`) — `auto` picks the single `/dev/v4l/by-id/*-video-index0` device and fails when more than one candidate exists; or an explicit `/dev/videoN`.
- `stereo` (default `true`) — `false` for a mono camera, `true` for a side-by-side stereo camera.
- `eye` (`left` | `right`, default `left`) — which half of a stereo frame is exposed; ignored for a mono camera.
- `width` / `height` / `fps` (default 640 / 480 / 30) — size of the returned image; for a stereo camera `width` is **per eye**.
- `fourcc` (default `MJPG`), `jpeg_quality` (default 85, 1–100).
- `frame_id` (default `camera`) — must name a frame of the URDF.
- `startup_timeout` (default 5 s) — fail init when no valid frame arrives.
- `max_frame_age` (default 1 s) — `snapshot` rejects stale frames.

## Dependencies and permissions

- Linux with V4L2, `uv` on `PATH`, and Robonix installed with this clone registered (`rbnx setup`).

- Python 3.10 to 3.12. `scripts/build.sh` creates the package environment from the `python3` on `PATH`; set `CAMERA_PYTHON` to use another interpreter.

- The system libraries that `opencv-python` loads. On Debian or Ubuntu:

  ```bash
  sudo apt-get install -y libgl1 libglib2.0-0
  ```

- The running user needs access to the V4L2 device (usually the `video` group).

`scripts/build.sh` creates the environment under `rbnx-build/venv` and installs everything listed in `requirements.txt`; no Python package needs to be installed by hand.

## Build and run

```bash
bash scripts/build.sh        # create rbnx-build/venv, install dependencies, generate bindings, compile check
bash scripts/start.sh        # needs a running Atlas; normally started by rbnx boot from a deployment manifest
rbnx caps -v | grep camera   # check the capability registered and the provider is ACTIVE
```

`rbnx build -p <this directory>` builds this package alone.

## Checks on the robot

- A `snapshot` response has the configured `width` × `height`. A mono camera shows its full view; a stereo camera shows the configured `eye` alone, not the other eye or the full stereo pair.
- The image header carries a fresh stamp (the host receive time) and the configured `frame_id`.

`on_shutdown` releases the capture device. There is no cleanup beyond that, so no `scripts/stop.sh` is provided.

## Safety

- This package drives no actuator; the only failure modes are capture or encoding failures, which surface as gRPC errors from `snapshot` (stale frame, capture failure, JPEG encode failure).
- This camera provides colour images only: no depth, no point cloud, no calibrated intrinsics. Do not build metric 3-D pipelines on it without separate calibration.
- Changing eye, crop or resolution invalidates any hand-eye calibration made with the previous settings; re-verify after any change.

## Layout

```text
package_manifest.yaml   config.spec   requirements.txt
README.md   README_zh.md
scripts/{build.sh, start.sh}
v4l2_camera/{__init__.py, main.py, camera.py}
```

## License

MulanPSL-2.0

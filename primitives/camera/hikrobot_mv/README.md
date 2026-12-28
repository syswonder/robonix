# Hikrobot MV Camera Primitive (`primitives/camera/hikrobot_mv`)

Robonix primitive for Hikrobot MV-series industrial cameras (GigE and USB3). It exposes the standard camera contracts, so skills and Pilot never see the camera SDK. Frames come from one of two transports:

- `mvs`: direct camera connection through the Hikrobot MVS SDK. This is the generic path for deployments wired directly to the camera.
- `aubo_vision`: optional relay through an AUBO controller's `visual_position` service (JSON-RPC, port 30210). Configure this mode in the robot's own manifest (for example `robots/aubo-i10h-b0/`) when the controller already owns the camera.

## Checked configurations

| Transport     | Camera                                                                                                      | Checked                                                                                                                                                                    | Not checked                          |
| ------------- | ----------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | ------------------------------------ |
| `aubo_vision` | MV-CS050-10GM (Mono8, 2448×2048) behind an AUBO i10H controller, `visual_position_standalone` 2.0.0-alpha.1 | `rbnx boot` in the robonix-aubo image: ACTIVE, snapshot over MCP (1224×1024 JPEG, 1.6 s), `mono8` stream at 0.5 Hz, latched intrinsics scaled to 1224×1024, clean shutdown | Pilot or Scene consuming it          |
| `mvs`         | none yet                                                                                                    | unit tests against a fake SDK                                                                                                                                              | real camera verification after merge |

## Contracts

| Contract                              | Endpoint                                | Notes                                                                       |
| ------------------------------------- | --------------------------------------- | --------------------------------------------------------------------------- |
| `robonix/primitive/camera/rgb`        | `<prefix>/image` (ROS 2, best effort)   | frames at up to `rate_hz`; `encoding` is `mono8` or `rgb8` by channel count |
| `robonix/primitive/camera/snapshot`   | MCP tool `snapshot`                     | one fresh frame as a JPEG `sensor_msgs/Image` (`encoding` `jpeg`)           |
| `robonix/primitive/camera/intrinsics` | `<prefix>/camera_info` (ROS 2, latched) | declared only when `intrinsics` is configured                               |

A monochrome camera publishes grayscale on `camera/rgb`. Consumers that decode by `encoding` handle `mono8`.

## Behaviour

- `INIT` validates config only. `ACTIVATE` opens the source, verifies that the sensor size matches `intrinsics` when set, fetches one frame at `width` × `height`, latches intrinsics, and starts the stream. `DEACTIVATE` stops the stream and releases the camera.
- Frames are resized to `width` × `height`: by the controller for `aubo_vision` (smaller frames transfer faster: 2.6 s full size, 0.84 s at 1224×1024, 0.53 s at 612×512), or by a box filter here for `mvs`.
- `intrinsics` holds the calibration of this camera and lens at full sensor size in the robot deployment manifest. The primitive scales `K` to the published size and passes plumb_bob distortion unchanged.
- `mvs` opens the camera exclusively in software-trigger mode and changes only volatile trigger settings and the GigE packet size. If another client holds the camera, activation fails.
- A failed stream frame is logged once and retried at `rate_hz`; `snapshot` returns the error directly.

## Dependencies and transports

- `mvs`: install the official Hikrobot MVS Linux SDK (from Hikrobot's download portal, typically under `/opt/MVS`), export `LD_LIBRARY_PATH=/opt/MVS/lib/64` and `PYTHONPATH=/opt/MVS/Samples/64/Python/MvImport`, and connect GigE cameras to the host's wired subnet.
- `aubo_vision`: requires network access to the AUBO controller's port `30210`; no extra SDK installation is required.

See `config.spec` for every field.

## Build and tests

Build MCP and lifecycle stubs from a ROS 2 environment with `rbnx` installed:

```bash
bash scripts/build.sh
```

Run unit tests (uses a fake service and fake MVS module; no ROS, SDK, or camera needed; resize and JPEG tests require Pillow):

```bash
PYTHONPATH=. python3 -m unittest discover -s tests -v
```

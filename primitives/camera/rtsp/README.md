# primitive-lynx_camera

Robonix wide-angle RGB camera primitive for the DeepRobotics Lynx S10. The S10's depth topic (`/DEPTH_IMAGE`) is registered but not flowing; its wide-angle RGB cameras are served over RTSP by a MediaMTX instance on the robot host. RTSP addresses, stream names, and login credentials belong in the robot's deployment configuration, not in this shared package. This package pulls the configured streams through `ffmpeg`, decodes them to BGR, and exposes the primary channel as `robonix/primitive/camera/rgb` plus a one-shot `snapshot` tool for LLM agents.

| source    | type                               | direction                                |
| --------- | ---------------------------------- | ---------------------------------------- |
| RTSP feed | H.264 → `sensor_msgs/Image` (bgr8) | in (declared as `camera/rgb` + snapshot) |

Exposed Robonix capabilities: `robonix/primitive/camera/rgb`, `robonix/primitive/camera/snapshot`.

## External dependencies

| dependency             | version                                    | how it is used                              |
| ---------------------- | ------------------------------------------ | ------------------------------------------- |
| ROS 2 Humble           | system install                             | `sensor_msgs/Image` and runtime environment |
| `rbnx` + `robonix-api` | Robonix install (`rbnx path robonix-api`)  | primitive runtime and codegen               |
| `ffmpeg`               | system package (`sudo apt install ffmpeg`) | RTSP TCP pull and MJPEG frame decoding      |
| NumPy, Pillow          | Python packages                            | BGR8 conversion and JPEG snapshot encoding  |
| MediaMTX               | robot host, deployment-provided            | H.264 RTSP source                           |

## Build & run

Set `LYNX_CAMERA_PYTHON` (or `LYNX_PYTHON`) to use a virtual environment.

```sh
rbnx codegen -p . --mcp
bash scripts/start.sh
```

See `CAPABILITY.md`. Depth is intentionally not provided (no flowing depth source on this robot); RGB-only, per the deployment decision.

Enable the front camera with this primitive config, keeping the real address and credentials in the robot's deployment manifest:

```yaml
channels:
  - {name: front, url: "rtsp://<robot-host>:<port>/<stream>", primary: true}
publish_hz: 5.0
frame_timeout_s: 5.0
sentinel_timeout_s: 15.0
```

Set `sentinel_timeout_s: 0` to connect in the background without blocking boot when the camera may be absent. Set Scene's `camera_provider_id: lynx_camera`. If Scene has explicit `observations`, also add `{kind: rgb, contract: robonix/primitive/camera/rgb, provider_id: lynx_camera, msg_type: Image}`. Camera and Scene must use the same ROS domain. `/cam` displays the image; `/api/camera` returns its preview. The primitive reconnects on missing frames, clears the cached frame while disconnected, and rejects stale snapshots.

## Test

The RTSP decoder, reconnect, and snapshot regression tests need Python, `pytest`, NumPy, and Pillow:

```sh
python3 -m pytest tests -q
```

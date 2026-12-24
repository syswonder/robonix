---
description: Lynx S10 wide-angle RGB camera primitive — RTSP pull, live RGB stream and on-demand snapshot
---

# lynx_camera — Lynx S10 wide-angle RGB camera primitive

The S10's depth topic `/DEPTH_IMAGE` has a registered publisher but carries no data (the perception stack is not running), while its wide-angle RGB cameras publish H.264 over MediaMTX on the robot host. RTSP addresses, stream names, and login credentials are supplied by the robot's deployment config; this shared package contains no network defaults. The primitive pulls the configured streams through `ffmpeg`, decodes them to BGR, and publishes every enabled channel as a standard `sensor_msgs/Image` (bgr8). The primary channel is additionally declared as `robonix/primitive/camera/rgb`, and `robonix/primitive/camera/snapshot` (rpc) returns the latest JPEG frame on demand for LLM agents.

## Interface

| Capability contract ID              | Mode      | Payload                 | Description                                                                              |
| ----------------------------------- | --------- | ----------------------- | ---------------------------------------------------------------------------------------- |
| `robonix/primitive/camera/rgb`      | topic_out | `sensor_msgs/Image`     | Continuous RGB stream (bgr8) of the primary channel on `/camera/<primary>/rgb/image_raw` |
| `robonix/primitive/camera/snapshot` | rpc       | `camera/GetCameraImage` | Latest frame of the primary channel, JPEG-encoded (`encoding='jpeg'`)                    |

Non-primary channels (`primary: false`) are only published as regular ROS 2 topics `/camera/<name>/rgb/image_raw`; they are not registered in the Atlas data plane, saving routing resources.

## Notes

- **RGB only**: no depth is provided (`/DEPTH_IMAGE` carries no data). Channel names and URLs are deployment-defined.
- `snapshot` returns a JPEG-encoded `sensor_msgs/Image` (`encoding='jpeg'`) that agents can consume directly as an image. It returns the latest decoded frame and reports an error when the stream is down or the cached frame is stale.
- `intrinsics`/`extrinsics` are not declared: the S10 camera geometry should come from URDF/TF and can be added later if needed.
- Streams are pulled through system `ffmpeg` over TCP, and `publish_hz` caps the output rate; OpenCV is not required. The decoder reconnects after the stream times out or ends, dropping the cached frame while disconnected.
- URLs are passed to `ffmpeg` from deployment config and are not logged, so credentials in the URL stay out of shared code and logs.

## Config (deployment manifest `config:`)

| key                  | default               | meaning                                                                                                                        |
| -------------------- | --------------------- | ------------------------------------------------------------------------------------------------------------------------------ |
| `channels`           | —                     | Channel list; each entry is `{name, url, enabled, primary}`                                                                    |
| `channels[].name`    | `video{i}`            | Channel name; determines the topic `/camera/<name>/rgb/image_raw` and frame_id                                                 |
| `channels[].url`     | —                     | RTSP URL, including any credentials; keep it in the robot deployment config                                                    |
| `channels[].enabled` | `true`                | Whether to pull the stream; `false` saves resources (no decode or DDS traffic)                                                 |
| `channels[].primary` | first enabled channel | Channel exposed as `camera/rgb` and `snapshot`                                                                                 |
| `qos`                | `best_effort`         | Declared QoS                                                                                                                   |
| `publish_hz`         | `10.0`                | Per-channel DDS publish rate limit                                                                                             |
| `jpeg_quality`       | `85`                  | JPEG quality of `snapshot`                                                                                                     |
| `frame_timeout_s`    | `5.0`                 | Reconnect when no complete frame arrives within this timeout; also the maximum accepted age of a snapshot frame                |
| `sentinel_timeout_s` | `20.0`                | Timeout waiting for the primary channel's first frame; set to `0` to connect in the background without blocking other services |

To keep only one stream and save resources, set `enabled` to `false` on the other channels; no code changes are needed.

# Driver CMD_INIT configuration; values below are package defaults, not
# calibrated Nianzhu-1Y settings. Set overrides in robonix_manifest*.yaml.
# Invalid documented values fail initialization. See README.md and the
# configuration module for backend prerequisites and cross-field checks.
# Unknown keys are logged and ignored. backend: v4l2 or fake.
# Example override: {device: /dev/v4l/by-id/your-camera, fps: 15}.
config:
  # str; non-empty path.
  # V4L2 device; prefer `/dev/v4l/by-id/...`.
  device: /dev/video0
  # str; `v4l2`, `fake`.
  # `fake` = scrolling colour bars, no hardware.
  backend: v4l2
  # int; >= 16.
  # requested width (px).
  width: 640
  # int; >= 16.
  # requested height (px).
  height: 480
  # int; >= 1.
  # requested frame rate; also paces the fake backend.
  fps: 15
  # str; non-empty.
  # `header.frame_id` of every image.
  frame_id: camera_optical_frame
  # str; non-empty.
  # ROS 2 topic for `camera/rgb`.
  topic: /uvc_camera/color/image_raw
  # float, seconds; >= 0.
  # close after this long with no subscriber or snapshot; 0 = close on the first idle check.
  idle_close_s: 5.0
  # float, seconds; >= 0.1.
  # gap between open attempts while streaming to a missing device.
  reopen_interval_s: 2.0
  # int; >= 0.
  # frames dropped after each open.
  warmup_frames: 3

config:
  camera_name: camera
  # Required: dabai_dcw, gemini330_series (335/335L/336/336L) or gemini2l.
  camera_model: null
  serial_number: ""
  usb_port: ""
  # device_num: 2
  device_preset: ""
  enable_depth: true
  depth_registration: true
  enable_point_cloud: false
  enable_imu: false
  enable_d2c_viewer: false
  # Override individual dimensions or frame rates here, or use profiles.
  color_format: MJPG
  # color_profile: 640x480x15
  # depth_profile: 640x480x15
  sentinel_timeout_s: 30.0
  stall_restart_s: 20.0
  restart_cooldown_s: 60.0
  restart_retry_s: 15.0
  snapshot_max_width: 640
  snapshot_jpeg_quality: 85
  snapshot_max_depth_m: 3.0
  expected_camera_key: ""
  max_depth_skew_s: 0.03
  timestamp_uncertainty_s: 0.05
  base_frame: base_link
  # cam_frame: camera_color_optical_frame
  # rgb_topic: /camera/color/image_raw
  # depth_topic: /camera/depth/image_raw
  # camera_info_topic: /camera/color/camera_info
  # intrinsics_topic: /camera/intrinsics
  # extrinsics_topic: /camera/extrinsics

# Applied before deployment overrides. Only the config block goes in the manifest.
model_defaults:
  dabai_dcw: {color_width: 640, color_height: 480, color_fps: 10, depth_width: 640, depth_height: 400, depth_fps: 10}
  gemini330_series: {color_width: 640, color_height: 480, color_fps: 15, depth_width: 640, depth_height: 480, depth_fps: 15}
  gemini2l: {color_width: 1280, color_height: 800, color_fps: 30, depth_width: 1280, depth_height: 800, depth_fps: 30}

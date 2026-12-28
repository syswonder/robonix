# Instance config accepted by v4l2_camera's on_init (CameraConfig.parse).
# Unknown keys are rejected ("Unknown config keys: ..."); init fails with a
# locateable error on any violation below, and on failure to open the device
# or to receive the first valid frame within startup_timeout.
# With stereo: true, width/height describe ONE eye and the device is opened at
# twice width. With stereo: false, they are the size of the returned frame.
config:
  # string, default: "auto".
  # "auto" picks the single /dev/v4l/by-id/*-video-index0 device (falls back to
  # /dev/video*) and FAILS when more than one candidate exists; or an explicit
  # V4L2 device path. Must be a nonempty string.
  device: auto

  # bool, default: true.
  # true: a side-by-side stereo camera. The device is opened at twice width and
  # eye selects which half is exposed.
  # false: a mono camera. The device is opened at width and the frame is used
  # whole; eye is ignored.
  stereo: true

  # string, left | right, default: left.
  # Which half of a stereo frame is exposed; only used when stereo is true. The
  # mapping to physical sides must be verified on the bench; init rejects any
  # other value.
  eye: left

  # int, pixels, default: 640; must be a positive integer.
  # Width of one eye for a stereo camera, of the frame otherwise.
  width: 640

  # int, pixels, default: 480; must be a positive integer.
  # Frame height.
  height: 480

  # int, frames/s, default: 30; must be a positive integer.
  # Requested capture rate; the device may negotiate a different one.
  fps: 30

  # string, exactly 4 characters, default: MJPG.
  # V4L2 pixel format fourcc passed to the device.
  fourcc: MJPG

  # string, nonempty, default: camera.
  # frame_id written into the snapshot header; must match the chosen eye frame
  # in the robot URDF.
  frame_id: camera

  # int, 1..100, default: 85.
  # JPEG quality of the snapshot encoding; init rejects values outside 1..100.
  jpeg_quality: 85

  # float, seconds, default: 5.0; must be finite and > 0.
  # Maximum wait for the first valid frame at start; a timeout fails init.
  startup_timeout: 5.0

  # float, seconds, default: 1.0; must be finite and > 0.
  # snapshot rejects frames older than this (monotonic-clock age).
  max_frame_age: 1.0

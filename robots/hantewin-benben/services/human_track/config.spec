# service-human-track provider instance configuration
#
# This file documents the YAML object passed through a robot deployment entry
# (the service's `config:` block → Driver(CMD_INIT, config_json)). It is a
# human- and model-readable contract, not a separately parsed schema.

required:
  provider_ids:
    type: mapping[string, string]
    description: Atlas provider IDs that back this service's inputs.
    supported_roles:
      rgb: robonix/primitive/camera/rgb
      cmd_vel: robonix/primitive/chassis/twist_in
    example:
      rgb: realsense_camera
      cmd_vel: benben_chassis

optional:
  engine:
    type: path
    default: weights/yolo11n.fp16.engine
    description: >-
      TensorRT FP16 engine for the C++ node (person detection, COCO class 0).
      Generated from weights/yolo11n.pt by scripts/build.sh; must be built on
      this Jetson (GPU architecture / TensorRT version specific). Relative
      paths resolve against the package root (service-human-track/). For
      backwards compatibility a `weights` value ending in `.engine` is also
      accepted.

  track_cmd_vel_topic:
    type: string
    default: /track_cmd_vel
    description: >-
      Intermediate ROS2 Twist topic published by the C++ node. The Python
      bridge subscribes to it and forwards angular.z to the real chassis
      cmd_vel topic (twist_in), decoupling detection from the chassis binding.

  imgsz:
    type: integer
    default: 640
    description: >-
      YOLO inference input size (pixels). Must match the TensorRT engine input
      shape (the node logs a warning and uses the engine's shape if they differ).

  conf:
    type: number
    default: 0.25
    description: YOLO person-detection confidence threshold.

  iou:
    type: number
    default: 0.45
    description: NMS IoU threshold for person boxes.

  search_ratio:
    type: number
    default: 0.3
    description: >-
      Half-width of the follow search window, as a fraction of image width.
      While a target is locked, only boxes whose center x lies within
      ±(search_ratio × width) of the last smoothed center x are considered, so
      the tracker keeps following the current person instead of jumping to a
      distant one.

  alpha:
    type: number
    default: 0.3
    description: >-
      EMA smoothing coefficient for the tracked center x, in (0, 1]. Lower
      values smooth harder (less jumping); 1.0 disables smoothing.

  lose_frames:
    type: integer
    default: 5
    description: >-
      Number of consecutive frames with no in-window box before the tracker
      drops the current target and re-acquires the largest (by area) box.

  angular_gain:
    type: number
    default: 1.5
    unit: rad/s per unit normalized error
    description: >-
      Proportional gain. angular_z = -angular_gain * (center_x - width/2) /
      (width/2), clamped to max_angular_z.

  max_angular_z:
    type: number
    default: 0.6
    unit: rad/s
    description: Maximum commanded angular velocity (magnitude).

  deadband:
    type: number
    default: 0.05
    description: >-
      Normalized center-error deadband (fraction of half image width) on the
      "forward" side (same side as the target when the turn started). Inside
      this threshold angular_z is 0.

  deadband_on:
    type: number
    default: 0.10
    description: >-
      Normalized center-error deadband on the "reverse" (overshoot) side — the
      side opposite to where the turn started. After the error crosses center,
      an error up to this threshold is still treated as centered so the robot
      does not immediately turn back. Typical value 2x deadband; clamped to
      >= deadband.

  invert_turn:
    type: boolean
    default: false
    description: >-
      Negate the turn direction. Set true if the robot turns away from the
      person instead of toward them (depends on camera mounting/mirroring).

  enabled_on_init:
    type: boolean
    default: true
    description: Start following immediately after CMD_INIT (vs. wait for `track enable`).

  target_timeout_s:
    type: number
    default: 0.5
    unit: seconds
    description: >-
      Stop (publish zero) when the newest RGB frame is older than this, i.e.
      the camera stream stalled or the person walked out of view.

  control_hz:
    type: number
    default: 50.0
    unit: Hz
    description: >-
      Fixed control-loop rate. Twist commands are published at this rate while
      enabled (zero included), decoupled from the camera/detection frame rate.

  camera_wait_s:
    type: number
    default: 10.0
    unit: seconds
    description: >-
      How long CMD_INIT waits for the first RGB frame before giving up on the
      camera provider (returns deferred so rbnx can retry once the primitive
      is online).

  rgb_qos:
    type: string
    default: best_effort
    description: QoS for the RGB subscription (best_effort | reliable).

  topic_remap:
    type: mapping[string, string]
    description: >-
      Advanced direct ROS topic override; provider_ids is preferred. Keys:
      rgb, cmd_vel.

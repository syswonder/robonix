specVersion: 1
description: Lite3 chassis. Hardware requires a unicast target_ip. Simulation uses an external ROS 2 bridge.
properties:
  backend: {type: string, enum: [hardware, simulation], default: hardware}
  state_frame_bytes: {type: integer, enum: [212, 220], description: Hardware state packet size including header. Defaults to 212.}
  target_ip: {type: string, description: Motion host IPv4 address. Hardware only.}
  target_port: {type: integer, minimum: 1, maximum: 65535, description: Hardware UDP destination. Defaults to 43893.}
  local_ip: {type: string, description: Optional robot-facing IPv4 bind address. Defaults to all local interfaces.}
  local_port: {type: integer, minimum: 1, maximum: 65535, description: Hardware feedback port. Defaults to 43897.}
  app_port: {type: integer, minimum: 1, maximum: 65535, description: Deprecated. Accepted for deployment compatibility and never bound.}
  odom_topic: {type: string, default: /odom}
  twist_in_topic: {type: string, default: /cmd_vel}
  odom_frame: {type: string, default: odom}
  base_frame: {type: string, default: base_link}
  odom_rate_hz: {type: number, description: Positive hardware publication rate cap. Defaults to the incoming rate.}
  publish_odom_tf: {type: boolean, default: true}
  use_sim_time: {type: boolean, default: false, description: Monitor simulation time through incoming odometry stamps.}
  sentinel_timeout_s: {type: number, default: 30.0}
  cmd_timeout_s: {type: number, minimum: 0.2, default: 0.5, description: Positive hardware command expiry in seconds.}
  health_topics: {type: object, description: Optional torso component names mapped to topic and type.}
  audio_bridge_port: {type: integer, minimum: 1, maximum: 65535}
  audio_card: {type: string}

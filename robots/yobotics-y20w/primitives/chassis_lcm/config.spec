specVersion: 1
properties:
  lcm_url: {type: string, default: "udpm://239.255.76.67:7667?ttl=1"}
  lcm_channel: {type: string, default: NAV_CONTROL}
  send_rate_hz: {type: number, default: 20.0, minimum: 1}
  max_linear_speed: {type: number, default: 0.9, minimum: 0}
  max_lateral_speed: {type: number, default: 0.3, minimum: 0}
  max_angular_speed: {type: number, default: 0.05, minimum: 0}
  default_duration_sec: {type: number, default: 0.5}
  max_duration_sec: {type: number, default: 2.0}
  walk_state: {type: integer, default: 0}
  stop_state: {type: integer, default: 0}
  stop_frame_count: {type: integer, default: 1, minimum: 1}
  dry_run: {type: boolean, default: true}

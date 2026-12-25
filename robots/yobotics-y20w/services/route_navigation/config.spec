specVersion: 1
properties:
  enabled: {type: boolean, default: false}
  socket_path: {type: string, description: "Defaults to ~/.cache/robonix-y20w/route.sock"}
  nav_setup: {type: string}
  config_path: {type: string}
  goals_path: {type: string}
  odom_ready_timeout: {type: number, default: 15.0}

specVersion: 1
properties:
  livox_setup: {type: string}
  lio_setup: {type: string}
  nav_setup: {type: string}
  start_livox: {type: boolean, default: true}
  start_lio: {type: boolean, default: true}
  start_navigation: {type: boolean, default: false}
  lio_mode: {type: string, default: relocation, enum: [relocation, mapping]}
  start_rviz: {type: boolean, default: false}

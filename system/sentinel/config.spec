specVersion: 1
description: >-
  Declare system.sentinel to start the JSON service before Executor and
  check capability calls against its rules.
properties:
  listen:
    type: string
    default: 127.0.0.1:50062
    description: Loopback address for checks, rule management and lifecycle.
  id:
    type: string
    default: sentinel
    description: Atlas provider ID matching system.executor.sentinel_provider_id.
  atlas:
    type: string
    description: Atlas endpoint inherited from system.atlas.listen by default.
  rules:
    type: string
    description: Active JSON rules file. Defaults to sentinel-rules.json under ROBONIX_DATA_DIR or rbnx-boot/data.
  rules_seed:
    type: string
    description: Validate and copy these rules only if the active file is missing.
  log:
    type: string
    enum: [debug, info, warn, warning, error]
    description: File log level for Sentinel.

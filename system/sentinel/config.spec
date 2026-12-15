specVersion: 1
description: >-
  Declare system.sentinel to start the local JSON service.
  Set system.executor.sentinel_provider_id separately to enable checks.
properties:
  listen:
    type: string
    default: 127.0.0.1:50062
    description: Loopback address for checks, rule management and lifecycle.
  id:
    type: string
    default: sentinel
    description: Atlas ID registered by the local JSON service.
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

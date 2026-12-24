specVersion: 1
description: Hardware-independent arm planning and measured execution. Workcell geometry and backend settings
  live in workcell_path; no MoveIt backend is provided.
properties:
  arm_provider_id:
    type: string
    description: Deployment instance providing standard typed arm RPCs, including info, state and stop.
    x-provider: robonix/primitive/arm/get_state
  workcell_path:
    type: string
    description: Deployment-owned workcell YAML. Relative paths resolve from ROBONIX_PICK_CONFIG_ROOT
      or the deployment root; the file owns calibration, motion limits and named joint poses.
  arm_protocol:
    type: string
    enum:
    - standard
    default: standard
    description: Only the standard arm RPC interface is supported.
  arm_state_max_age_s:
    type: number
    default: 2.0
    minimum: 0
    maximum: 10
    description: Maximum age of measured arm acquisition timestamps in seconds. Must be strictly greater
      than zero and at most 10.
  motion_state_path:
    type: string
    default: ''
    description: Optional deployment-relative motion request journal. Empty disables persistence. A typical
      deployment uses rbnx-boot/motion/requests.json.
required:
- arm_provider_id
- workcell_path

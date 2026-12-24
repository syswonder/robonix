specVersion: 1
description: Pick/place orchestration using calibrated grasp planning, arm manipulation and a configured
  end effector. Execution policy belongs to the deployment profile.
properties:
  object_detect_for_arm_provider_id:
    type: string
    description: Deployment instance of the object detector.
    x-provider: robonix/service/perception/object_detect/detect_object
  grasp_planning_provider_id:
    type: string
    description: Deployment instance of calibrated grasp planning.
    x-provider: robonix/service/perception/grasp_pose/grasp_request
  arm_manipulation_provider_id:
    type: string
    description: Deployment instance of arm manipulation.
    x-provider: robonix/service/manipulation/inspect
  end_effector_kind:
    type: string
    enum:
    - gripper
    - hand
    default: gripper
    description: End-effector interface to use.
  end_effector_provider_id:
    type: string
    description: Deployment instance of the selected gripper or hand.
    x-provider: true
  workcell_path:
    type: string
    description: Deployment-owned workcell YAML. Relative paths resolve from ROBONIX_PICK_CONFIG_ROOT
      or the deployment root; the file owns calibration, motion limits and named joint poses.
  profiles_path:
    type: string
    description: Deployment-owned grasp profiles YAML. Relative paths resolve from the deployment root.
      Execution policy belongs to profiles.<id>.execution.
  default_profile_id:
    type: string
    description: Default profile key in the profiles YAML.
  gripper_feedback_transport:
    type: string
    enum:
    - grpc
    - ros2
    default: grpc
    description: Measured gripper feedback transport.
  hand_feedback_transport:
    type: string
    enum:
    - mcp
    - ros2
    default: mcp
    description: Measured hand feedback transport.
  tool_feedback_max_age_s:
    type: number
    default: 2.0
    minimum: 0
    maximum: 10
    description: Maximum measured end-effector feedback age in seconds; strictly greater than zero and
      at most 10.
  task_state_path:
    type: string
    description: Optional JSON path for persisting async pick/place operation state across restarts.
required:
- object_detect_for_arm_provider_id
- grasp_planning_provider_id
- arm_manipulation_provider_id
- end_effector_provider_id
- workcell_path
- profiles_path
- default_profile_id

config:
  object_detect_for_arm_provider_id: object_detect_for_arm
  grasp_planning_provider_id: grasp_planning
  arm_manipulation_provider_id: arm_manipulation
  end_effector_kind: gripper
  end_effector_provider_id: tool
  workcell_path: config/manipulation/workcell.yaml
  profiles_path: config/manipulation/grasp_profiles.yaml
  default_profile_id: tabletop
  gripper_feedback_transport: grpc  # grpc / ros2
  hand_feedback_transport: mcp  # mcp / ros2
  tool_feedback_max_age_s: 2.0
  # Execution policy belongs to profiles.<id>.execution, not this binding.

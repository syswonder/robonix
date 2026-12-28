specVersion: 1
description: Calibrated planar grasp candidates. Image bounding boxes alone are not executable grasp poses;
  workcell geometry and profiles remain deployment-owned.
properties:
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
    description: Profile key in the profiles YAML, used when a request does not select a profile.
required:
- workcell_path
- profiles_path
- default_profile_id

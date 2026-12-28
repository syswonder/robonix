# Arm manipulation

Plan, check and execute named, joint and Cartesian arm motion. The native backend reports endpoint checks. The model backend samples the path and submits timed joint trajectories.

Bind arm_provider_id to a standard arm primitive exposing info, get_state and stop, and enable when needed. Native motion also needs move_pose, move_joints and solve_ik with status and cancel. Model motion uses execute_trajectory with status and cancel. Supply deployment-owned workcell_path and a complete URDF/MJCF model before enabling collision_model_complete. Named targets require joints_rad. Only SUCCEEDED with outcome=CONFIRMED confirms measured completion. Inspect and ensure_ready do not move the arm. Unknown outcomes require state inspection and a confirmed stop before another command.

## Deployment

Keep instance names, calibration, device addresses and credentials in the robot deployment. Relative configuration paths resolve from the deployment root. Set ROBONIX_PICK_CONFIG_ROOT when running independently.

```yaml
service:
  - name: arm_manipulation
    path: ${ROBONIX_SOURCE_PATH}/services/arm_manipulation
    config:
      arm_provider_id: arm
      workcell_path: config/workcell.yaml
      arm_protocol: standard
      arm_state_max_age_s: 2.0
      motion_state_path: rbnx-build/motion/requests.json
```

All configuration fields, types, defaults, and constraints are formally specified in [`config.spec`](config.spec).

Install Robonix, uv and Python 3.11, then run from this directory.

```bash
rbnx validate .
bash scripts/build.sh
PYTHONPATH="$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types" rbnx-build/venv/bin/python -m unittest discover -s tests -v
```

The deployment owns lifecycle through rbnx boot. Read [CAPABILITY.md](CAPABILITY.md), [configuration](config.spec) and the retained [Chinese usage guide](README-zh.md) for operation details. Package identity and version remain unchanged.

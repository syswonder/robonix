# Pick, place and home

Orchestrate detection, calibrated grasp planning, checked arm motion and measured tool feedback. The skill delegates camera calibration and placement routes to services.

Bind object_detect_for_arm_provider_id, grasp_planning_provider_id, arm_manipulation_provider_id and end_effector_provider_id in the deployment. Detection remains an independently maintained external package. Supply matching workcell_path and profiles_path. Invalid grasp positions, missing calibration, stale feedback and uncertain motion stop the sequence. Never turn an ordinary detection box into a grasp coordinate. Grippers require info, open, grip and measured state. Hands require explicitly configured postures and a measurable holding criterion. An open stationary tool is required for pick and home. Confirmed holding is required for place.

## Deployment

Keep instance names, calibration, device addresses and credentials in the robot deployment. Relative configuration paths resolve from the deployment root. Set ROBONIX_PICK_CONFIG_ROOT when running independently.

```yaml
skill:
  - name: pick
    path: ${ROBONIX_SOURCE_PATH}/skills/pick
    # Supply the config fields from config.example.yaml.
```

Install Robonix, uv and Python 3.11, then run from this directory.

```bash
rbnx validate .
bash scripts/build.sh
PYTHONPATH="$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types" rbnx-build/venv/bin/python -m unittest discover -s tests -v
```

The deployment owns lifecycle through rbnx boot. Read [CAPABILITY.md](CAPABILITY.md), [configuration](config.spec) and the retained [Chinese usage guide](README-zh.md) for operation details. Package identity and version remain unchanged.

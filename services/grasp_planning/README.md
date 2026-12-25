# Grasp planning

Generate grasp candidates and ordered placement phases from calibrated observations and deployment-owned profiles. This service does not command hardware.

The caller supplies observation, detection, profile_id and ToolDescriptor. Supply the same workcell_path and profiles_path used by pick. Planar coordinates require calibration coverage and a valid mapping into the robot base frame. A detection bounding box alone is not a grasp position. Reject stale observations, frame mismatches, invalid calibration, unsupported tool geometry and excessive width. The deployed tabletop profiles support planar grasping. Other strategies require explicit calibrated profiles and separate validation. Returned phases include bounded tool actions and motion path, speed and attached-payload flags. Positions are metres and quaternions use xyzw.

## Deployment

Keep instance names, calibration, device addresses and credentials in the robot deployment. Relative configuration paths resolve from the deployment root. Set ROBONIX_PICK_CONFIG_ROOT when running independently.

```yaml
service:
  - name: grasp_planning
    path: ${ROBONIX_SOURCE_PATH}/services/grasp_planning
    config:
      workcell_path: config/workcell.yaml
      profiles_path: config/grasp_profiles.yaml
      default_profile_id: tabletop
```

All configuration fields, types, defaults, and constraints are formally specified in [`config.spec`](config.spec).

Install Robonix, uv and Python 3.11, then run from this directory.

```bash
rbnx validate .
bash scripts/build.sh
PYTHONPATH="$PWD:$PWD/rbnx-build/codegen/proto_gen:$PWD/rbnx-build/codegen/robonix_mcp_types" rbnx-build/venv/bin/python -m unittest discover -s tests -v
```

The deployment owns lifecycle through rbnx boot. Read [CAPABILITY.md](CAPABILITY.md), [configuration](config.spec) and the retained [Chinese usage guide](README-zh.md) for operation details. Package identity and version remain unchanged.

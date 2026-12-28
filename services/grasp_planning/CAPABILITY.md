# Grasp planning

Generate grasp candidates and ordered placement phases from calibrated observations and deployment-owned profiles. This service does not command hardware.

The caller supplies observation, detection, profile_id and ToolDescriptor. Supply the same workcell_path and profiles_path used by pick. Planar coordinates require calibration coverage and a valid mapping into the robot base frame. A detection bounding box alone is not a grasp position. Reject stale observations, frame mismatches, invalid calibration, unsupported tool geometry and excessive width. The deployed tabletop profiles support planar grasping. Other strategies require explicit calibrated profiles and separate validation. Returned phases include bounded tool actions and motion path, speed and attached-payload flags. Positions are metres and quaternions use xyzw.

Requests use typed IDL fields. The ok field acknowledges a call and does not prove physical completion.

| Method          | Request and response                                                   |
| --------------- | ---------------------------------------------------------------------- |
| `grasp_request` | [GraspRequest.srv](capabilities/lib/grasp_recipe/srv/GraspRequest.srv) |
| `plan_place`    | [PlanPlace.srv](capabilities/lib/grasp_recipe/srv/PlanPlace.srv)       |

Do not replay motion after a timeout or an uncertain outcome. Resolve operation status and confirm stopping first.

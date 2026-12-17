<!-- SPDX-License-Identifier: MulanPSL-2.0 -->

# Outdoor reference-route execution v1

The outdoor service follows an ordered reference path provided by a caller. It uses `robonix/service/navigation_outdoor`. The indoor navigation namespace and wire types are independent.

| Capability                | Type                                          | Operation                                                                   |
| ------------------------- | --------------------------------------------- | --------------------------------------------------------------------------- |
| `follow_reference`        | `outdoor_execution/srv/FollowReference`       | Submit a reference path and request ID with optional map identity           |
| `follow_reference/status` | `outdoor_execution/srv/FollowReferenceStatus` | Poll the accepted run for a terminal state                                  |
| `follow_reference/cancel` | `outdoor_execution/srv/Cancel`                | Request cancellation of the accepted run                                    |
| `status`                  | `outdoor_execution/srv/Status`                | Read a run or the provider's current state                                  |
| `cancel`                  | `outdoor_execution/srv/Cancel`                | Cancel the identified run                                                   |
| `stop`                    | `outdoor_execution/srv/Stop`                  | Stop the execution service                                                  |
| `costmap`                 | `nav_msgs/msg/OccupancyGrid`                  | Publish the execution costmap in its declared frame                         |
| `snapshot`                | `outdoor_execution/srv/Snapshot`              | Optional, read-only: `layer` is `global`, `local` or `cloud`                |
| `calibrate_heading`       | `outdoor_execution/srv/CalibrateHeading`      | Optional operator calibration: `prepare`, token-confirmed `start`, `cancel` |

The two optional RPCs are gRPC only and return `ok`, `detail` and `result_json`. Grid snapshots include frame, origin, dimensions, resolution, age, map transform and a PNG data URI. Cloud snapshots include `frame_id`, `count` and `points_b64` (little-endian float32 XYZ in `base_link`). An unavailable snapshot affects only its own layer. Heading requests use `request_json`; never start on a preparation call.

The remaining RPC interfaces support gRPC and MCP. Costmap uses ROS 2. Scene resolves endpoints through Atlas for the selected provider. Lifecycle uses the shared `robonix/lifecycle/driver`.

For semantic destinations, Scene's `list_outdoor_targets` reads the active map and `resolve_outdoor_target` prepares an execution request using Mapping. Pass its `execution_json` unchanged to `follow_reference`. Executor uses the companion RPCs to track that run through arrival or cancellation. The MCP `status` result exposes `running` while the run is active or its state cannot be confirmed. The detailed Navigation state stays in `status_json`.

The imported contract definitions retain the [OutdoorNav MIT notice](../../LICENSES/OutdoorNav-MIT.txt).

For Scene, the empty-run `status_json` includes `ready`, `not_ready_reasons`, `pose`, `localization_grade`, `coordinate_reference` and `task` (null or current run). The coordinate reference identifies the map by `map_id`, `version`, `origin_wgs84`, `frame_id` (`map`), `axes` (`east_north`), `map_offset_xy_m`, `reference_point`, and, for a calibrated antenna, `antenna_xy_m`. Report `chassis` with `fresh` and the standard chassis status fields only for the selected body. Optional `heading_calibration` describes the survey phase and whether it is active. The planner must reject stale input and mismatched references. Success means arrival and confirmed standstill.

<!-- SPDX-License-Identifier: MulanPSL-2.0 -->

# Outdoor reference-route execution v1

The outdoor service follows an ordered reference path provided by a caller. It uses `robonix/service/navigation_outdoor`. The indoor navigation namespace and wire types are independent.

| Capability | Type | Operation |
| --- | --- | --- |
| `follow_reference` | `outdoor_execution/srv/FollowReference` | Submit a reference path and request ID with optional map identity |
| `follow_reference/status` | `outdoor_execution/srv/FollowReferenceStatus` | Poll the accepted run for a terminal state |
| `follow_reference/cancel` | `outdoor_execution/srv/Cancel` | Request cancellation of the accepted run |
| `status` | `outdoor_execution/srv/Status` | Read a run or the provider's current state |
| `cancel` | `outdoor_execution/srv/Cancel` | Cancel the identified run |
| `stop` | `outdoor_execution/srv/Stop` | Stop the execution service |
| `costmap` | `nav_msgs/msg/OccupancyGrid` | Publish the execution costmap in its declared frame |

The RPC interfaces support gRPC and MCP. Costmap uses ROS 2. Scene resolves endpoints through Atlas for the selected provider. Lifecycle uses the shared `robonix/lifecycle/driver`.

For semantic destinations, Scene's `list_outdoor_targets` reads the active map and `resolve_outdoor_target` prepares an execution request using Mapping. Pass its `execution_json` unchanged to `follow_reference`. Executor uses the companion RPCs to track that run through arrival or cancellation. The MCP `status` result exposes `running` while the run is active or its state cannot be confirmed. The detailed Navigation state stays in `status_json`.

The imported contract definitions retain the [OutdoorNav MIT notice](../../LICENSES/OutdoorNav-MIT.txt).

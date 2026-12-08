<!-- SPDX-License-Identifier: MulanPSL-2.0 -->

# Outdoor reference-route execution v1

The outdoor service follows an ordered reference path provided by a caller. It uses `robonix/service/navigation_outdoor`. The indoor navigation namespace and wire types are independent.

| Capability | Type | Operation |
| --- | --- | --- |
| `follow_reference` | `outdoor_execution/srv/FollowReference` | Submit a reference path and request ID with optional map identity |
| `status` | `outdoor_execution/srv/Status` | Read a run or the provider's current state |
| `cancel` | `outdoor_execution/srv/Cancel` | Cancel the identified run |
| `stop` | `outdoor_execution/srv/Stop` | Stop the execution service |
| `costmap` | `nav_msgs/msg/OccupancyGrid` | Publish the execution costmap in its declared frame |

The RPC interfaces support gRPC and MCP. Costmap uses ROS 2. Scene resolves endpoints through Atlas for the selected provider. Lifecycle uses the shared `robonix/lifecycle/driver`.

The imported contract definitions retain the [OutdoorNav MIT notice](../../LICENSES/OutdoorNav-MIT.txt).

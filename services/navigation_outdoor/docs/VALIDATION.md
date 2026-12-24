# Isolated validation and mapping to the original functionality

Date: 2026-11-03. The Lynx was not connected, no real motion was performed, and nothing was deployed to the NX.

## Verified

1. **Robonix package validation**: the real CLI `rbnx validate` passed and recognized the package's 6 capabilities.
2. **Official code generation**: after building the official `robonix-codegen` / `rbnx`, the real `rbnx codegen --mcp` passed, validating 68 generated Python modules; no ROS 2 IDL overlay was generated. The SDK common tree reports missing dependencies for 3 unrelated IDLs; all contracts in this package generated successfully.
3. **26 tests passed**: using the real Robonix API, official generated protobuf/MCP types and Humble messages; including real localhost gRPC Driver INIT/ACTIVATE/DEACTIVATE/SHUTDOWN, configuration errors, Deferred on missing dependencies, reference execution/status/cancel calls and MCP typed handlers. The worker in the wire tests is a controlled test double; do not treat it as a real Nav2 test.
4. **The new service's standalone real-worker test passed**: `tests/manager_smoke.py` imports nothing from the original repository; virtual point clouds and external Odometry/TF/readiness state drive the real Nav2 and new manager. It is inactive after INIT; after activation it completes a route and confirms a stop; a second task deactivates it and confirms cancel and stop; shutdown reaps the process groups it owns. See `validation/manager-smoke.json`.
5. **Original web task scenarios passed**: the original business layer, original virtual RTK/WIT inputs and original web tests are still used; only navigation execution was replaced by this service. The original `lynx_navigation` / original watchdog were not started. Completed an off-road goal, a real obstacle ring blocking and recovery, arrival stop, cancel, replacement, heading-loss stop and rejection of new requests, new task after recovery, and application preservation. Final virtual velocity was zero. See `validation/service-flow.json`.

Items 4 and 5 verify, respectively, “the new package runs independently” and “the original business chain keeps all functionality when connected”; they do not claim equivalence merely through imports or mocks.

## Mapping from original functionality

| Original part                                               | New implementation                        | How it is preserved                                                                                                             |
| ----------------------------------------------------------- | ----------------------------------------- | ------------------------------------------------------------------------------------------------------------------------------- |
| RouteGuidance ordered ~6 m window                           | core/guidance.py                          | Extracted directly; does not jump to the second half of a U-shaped route                                                        |
| Short-window NavFn + continuous FollowPath                  | executor.py                               | Main methods are compared by AST against the frozen original source                                                             |
| Planning/control failure budget, temporary blockage waiting | core/tasks.py / executor.py               | Original logic extracted; original web blockage-recovery case passes                                                            |
| Original final watchdog                                     | guard.py                                  | AST equality checks for tick/scan/receive/geo/check_owners; replay cases for stream loss/NaN/speed limiting/reverse prohibition |
| Separate 3 m task arrival and controller 0.5 m limit        | runtime.py.prepare_route                  | Keeps task-level tolerance; no window “arrives” early                                                                           |
| Cancel/replace/final stop confirmation                      | executor.py / requests.py                 | Old controller release and new task ownership are serialized; verified by scenario cases                                        |
| +inf scan means free space, not stream loss                 | core/scan_health.py                       | Extracted directly with unit tests                                                                                              |
| Read-only dynamic costmap                                   | core/costmap_view.py / costmap capability | No static road or building priors added                                                                                         |

The only explicit boundary change is that the seam where the original executor generated road reference routes is replaced by **reading an externally submitted reference polyline**, which is preserved in the first execution snapshot. Road weights, places and UI are not moved into the service. The frozen source references and SHA-256 hashes are recorded in this repository, and runtime does not depend on a sibling outdoorNav.

## Not yet claimed

- No verification on real NX/Jetson hardware, and no real chassis output was executed.
- Not claiming the complete production `rbnx boot` (Atlas, real providers, chassis bridge) has run end to end; CLI manifest/codegen, SDK Driver/RPC/MCP, the real worker and the original business loop have been verified separately.
- The components built by the local `build.sh` script have been verified; the current test container is Ubuntu 22.04 while the host that temporarily built the CLI has a newer glibc, so the full CLI cannot run directly inside the container. Code generation used the host CLI plus the container Python; deployment must use a Robonix CLI compatible with the target system.
- Not claiming the two motion runs match point-for-point or in timing; equivalence means the corresponding execution/safety semantics and scenario outcomes, not tick-for-tick equality of controller floating-point calculations.

## Local test conditions

ROS 2 Humble x86, Docker local DDS (domain 94 or 95, localhost-only), commands only reach virtual topics; NavFn, DWB, velocity smoothing and laser projection are real nodes. Python SDK environment pins `mcp<2.0.dev0` and `fastmcp<4`.

## Supplemental manual web entry

Added a kept-alive `scripts/demo_web.sh` and gRPC ExecutionClient. Browser testing covered point selection, planning, gRPC dispatch, virtual vehicle displacement and cancel-stop, with the reference polyline matching point-for-point; see `validation/web-handoff.json`. Verified restart after stop and that a duplicate start is rejected without affecting the existing instance. The earlier full web task scenario records come from the first business adaptation layer; after this gRPC integration the manual path was verified separately, and the two are not conflated as “all complete automated scenarios rerun over gRPC”.

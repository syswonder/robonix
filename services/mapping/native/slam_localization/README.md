# SLAM Toolbox mapping, localization and saved-graph compatibility

SLAM Toolbox 2.6.10's asynchronous mapping and localization callbacks call `shouldProcessScan`, whose outer motion gate checks translation but not heading. With insufficient translation, a turn can be discarded before scan matching. This is independent of robot model or drive type.

This package links a small localization subclass against the installed 2.6.10 libraries. It replaces the outer callback admission rule with translation OR normalized heading change. The configured ROS parameters `minimum_travel_distance` and `minimum_travel_heading` are read directly in metres and radians. This avoids the degree-returning Karto heading getter in 2.6.10. Time interval, throttle, pause, first scan/reset and five-callback warm-up behavior remain. Gate state belongs to each node.

Initial linked candidate discovery, matching scores/search, optimization, map loading, ROS interfaces, subscription QoS and map redraw frequency stay upstream. The historical-chain assembly also handles sparse per-sensor StateIds as described below. The mapping launch uses `map_slam_mapping_node`, a subclass of the installed asynchronous mapper that applies the same MotionGate before upstream addScan. It keeps the upstream mapping services and the saved-graph and regional preload policies. RTAB-Map is unchanged. Admitting a turn does not guarantee a correct match or absolute localization accuracy.

## Saved graphs after scan retirement

Retiring empty scans preserves retained poses, UniqueIds and per-sensor StateIds. Karto 2.6.10 nevertheless uses the remaining scan count as an exclusive StateId bound in `FindNearChains`. Sparse numbering can truncate forward walks, produce overlapping chains and fail to exclude the current scan's own chain. A connected, cold-loadable map can therefore still trigger expensive repeated associations after restart.

`sparse_chains.cpp` walks the actual ordered graph index for each sensor. It retains upstream near-candidate discovery, geometric stopping conditions, chronological ordering and current-chain exclusion. It does not cap candidate counts, change match thresholds, disable response expansion, renumber scans, rewrite saved maps or alter retained poses/constraints.

The localization executable links this definition directly. Continuing mapping from a saved graph loads the same package-owned implementation only into the SLAM process. Fresh mapping loads no adapter. Pending regional rebuilds keep their existing region-specific adapter, whose traversal already uses actual index keys. Python scan/TF adapters and RTAB-Map receive no new preload.

## Online recovery of disconnected saved scans

The localization node snapshots the highest saved StateId per sensor after loading its pose graph. New scans must receive higher IDs. During synchronous Karto matching, a missing historical link permits a spatial search through that sensor's saved vertices in StateId order. Each recovered chain needs a normal-radius anchor and the configured minimum size. The support radius is at least 2.5 m. A successful recovery permits six further attempts while links exist but remain insufficient. An adequate saved chain clears this allowance. Recovery is linear in the number of saved vertices on fallback. Continued mapping and calls outside the localization scope retain the original traversal. Reload through loadPoseGraphByParams or start a new node when changing maps. Live graph replacement during matching is unsupported.

## Build and use

With the deployment's ROS environment sourced:

```sh
bash scripts/build_slam_graph_tool.sh
ctest --test-dir rbnx-build/slam-graph-tool -R 'localization_|mapping_turn_' --output-on-failure
```

The normal package Docker build and native build (when slam_toolbox is present) include this target. The localization launch defaults to `rbnx-build/slam-graph-tool/map_slam_localization_node`. Missing binaries produce an explicit build error rather than silently losing the fix. Installed SLAM Toolbox must be exactly 2.6.10; other versions require reviewing the callback and Karto API before extending support. No files under `/opt/ros` are modified.

The default belongs to the mapping service and needs no deployment-owned executable, robot-specific path, or extra environment setting. The previous uncommitted external-executable hook is removed. Building alone does not replace a running process.

## Regression coverage

Pure C++ checks cover rotation, translation, angle wrapping, pause, throttle, minimum interval, reset, invalid poses and independent node state. Integration checks call the installed upstream callback and the fixed callback with identical synthetic TF/scans: upstream skips pure rotation, while the fixed callback admits it; a second heading threshold checks that ROS configuration is honored. Mapping tests count actual Karto vertices with ray-cast room scans. Localization tests intercept matching at `addScan`; these tests prove admission behavior, not scan-matching accuracy. Synthetic two-sensor maps additionally pass through empty-scan retirement and independent cold loading. Tests cover dense-map equivalence, sparse-map reference coverage, repeated-chain prevention, current-chain exclusion and unchanged retained poses. An unmodified-upstream test reproduces the same sparse-ID defect. They run in an isolated local ROS domain with no robot connections or real map inputs.

Upstream reference: https://github.com/SteveMacenski/slam_toolbox/blob/2.6.10/src/slam_toolbox_common.cpp#L462

## Source and dependencies

The admission policy, node adapter and synthetic tests are package-owned MulanPSL-2.0 source. No upstream implementation/template or library binary is vendored here. Installed SLAM Toolbox/Karto are dynamically linked dependencies; their licenses and notices remain applicable to those dependencies and to binary distribution. This source license does not relicense those libraries. The package source is self-contained; no deployment patches are required.

Dependency sources and notices:

- https://github.com/SteveMacenski/slam_toolbox/tree/2.6.10
- https://github.com/SteveMacenski/slam_toolbox/blob/2.6.10/LICENSE
- https://github.com/SteveMacenski/slam_toolbox/blob/2.6.10/lib/karto_sdk/src/Mapper.cpp

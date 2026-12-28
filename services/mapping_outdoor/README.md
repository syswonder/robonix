# Robonix Outdoor Mapping Service

**English** | [Chinese](README-zh.md)

Record outdoor routes while manually driving the robot, turn the survey into a road network, and plan a reference route for Navigation. Scene provides the recording, merge and map selection interface. The service can also record and export gait annotations for a legged robot.

## Deployment configuration

Add outdoor mapping to your robot deployment manifest (`robonix_manifest.yaml`):

```yaml
service:
  - name: mapping_outdoor
    path: ${ROBONIX_SOURCE_PATH}/services/mapping_outdoor
    config:
      reference_point: base_link
      localization_provider_id: localization_outdoor
      gnss_provider_id: gnss
      locomotion_mode: wheeled
      data_dir: rbnx-build/data
```

All accepted fields, types, defaults, and constraints are defined in [`config.spec`](config.spec).

## Build and deploy

Use ROS 2 Humble, colcon and a Robonix runtime with the central `map`, `map_outdoor` and GNSS contracts. The build uses `uv` when available. Otherwise, prepare the ROS-compatible system Python with the required dependencies. `OUTDOOR_MAP_PYTHON` selects the interpreter.

```bash
source /opt/ros/humble/setup.bash
bash scripts/build.sh
```

The build generates gRPC/MCP bindings and builds the `map` and `gnss` ROS 2 packages. Merge the [deployment example](config/deployment.example.yaml) into the robot's manifest, use a persistent `data_dir`, and point `gnss_provider_id` at the GNSS primitive already running on the robot. See [deployment](docs/deployment-zh.md) for Scene configuration and [new-site setup](docs/new-site-zh.md) for bringing the stack to another site.

## Configure the survey

| Setting                         | Deployment choice                                                                                                                                                                                                                 |
| ------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| `locomotion_mode`               | `legged` uses the actual `gait` in `robonix/primitive/chassis/status` (String JSON), even in manual mode. Configure `gait.contract` and `gait.provider_id`. `wheeled` records without subscribing to gait.                        |
| `reference_point`               | For new Ranger maps, use `base_link` with `localization_provider_id` and an explicit `origin_wgs84` shared with Localization. Mapping waits for localization capture readiness and records the compensated robot pose.            |
| Legacy `gnss_antenna` reference | Maps and recordings without a reference field use the antenna convention. Keep follow-up surveys and merges in the same reference frame. Precise conversion requires synchronized historical attitude and the measured lever arm. |
| `seed_example_map`              | Set to `false` for field capture. The bundled campus map is intended for demonstration in an empty compatible deployment.                                                                                                         |

The semantic source records no vendor codes. Feedback freshness includes both `motion_feedback_age_s` and time since receipt. The current `supported_gaits` determines which roads a legged body can plan. Stale or invalid feedback cannot enable a route. The service exports semantic `gait` intervals only, without raw codes. With wheels, flat roads and explicitly wheel-surveyed roads are eligible; stairs and unknown segments are blocked. A wheeled route has quality intervals and no gait instructions. No available detour means a planning error, not a direct approach across closed roads.

Old legged maps are interpreted with their own saved `gait_code_map`, never the current body's table. Label/code disagreement fails planning. Older wheel recordings without a verified traversal requirement are not silently treated as flat. Reading an older map does not modify it. Appending, merging and recovering still require compatible survey metadata and coordinates. For recordings without metadata, supply the verified `legacy_locomotion_mode` and, when needed, `legacy_gait_code_map`. An explicit raw topic plus `msg_type` and `field` is only for existing deployments.

## Record, save and use a map

1. In Scene, wait for fresh inputs and capture readiness. Start a new recording or extend a compatible loaded map, then drive the route manually.
2. Finish the recording to build the draft. Processing filters isolated jumps and fits a centerline while preserving boundaries from pauses, invalid fixes and genuine measurement gaps.
3. Review and confirm each proposed road connection or overlap. A nearby or crossing pair of roads is only a candidate until confirmed.
4. Save the result under a new map ID and explicitly load it. Loading lets Scene bind the map identity, version and origin to Localization. For a `base_link` map the origin comes from deployment; for a new antenna-reference map it comes from the first usable GNSS fix. Extensions keep the loaded map origin.
5. In Scene, preview a route along the recorded network. Select a goal within 2 m of a measured road. An off-road start requires a suitable road annotated as flat. When Navigation is ready, send the route to the separate execution service.

Raw events and session metadata are under `recordings/<session>/events.jsonl` and `session.json`. Processed tracks are in `processed.json`, and saved maps in `maps/<map_id>/map.json`. To resume an interrupted recording, send `{"action":"recover","session_id":"<id>"}` to `capture`; recovery keeps complete events and ignores a truncated final line. Merge work is capped at two million segment comparisons. If the limit is reached, the raw recordings remain available and the survey can be split into smaller maps.

## Interfaces and local checks

- `robonix/service/map` provides save, load, list, delete and mode over gRPC/MCP, with lifecycle over ROS 2.
- `robonix/service/map_outdoor` provides `get_map`, `capture`, `status`, `preview_merge`, `apply_merge` and `plan_route` over gRPC/MCP. Outdoor requests use `request_json` and return `ok`, `detail` and `result_json`. See the [navigation handoff](docs/navigation-handoff-zh.md) for route fields and version checks.

Run `PYTHONPATH=. python3 -m pytest -q tests` in the package environment. For a synthetic Scene example, source Humble and the built ROS 2 IDL overlay, and run the integration script from that environment with CycloneDDS and Scene dependencies installed:

```bash
export PYTHONPATH="$(rbnx path robonix-api):${PYTHONPATH:-}"
python3 scripts/integration.py --robonix /absolute/path/to/robonix --serve --port 50109
```

Open [the synthetic outdoor demo](http://127.0.0.1:50109/outdoor). The demo uses a separate ROS domain and synthetic inputs. See the [validation notes](docs/validation-zh.md) for the scope of the checks.

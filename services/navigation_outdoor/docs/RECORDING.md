# Run-time data recording

During navigation the service writes localization, IMU, control commands, chassis feedback and 2D scans to JSONL for retrieval and review after testing.

## When recording runs

Recording starts when the operator clicks Execute and the task enters planning; it stops when the task succeeds, fails or is canceled. Canceling before planning creates no directory, and an idle service writes nothing to disk.

## Where files are stored

```
<run_dir>/records/<YYYYmmdd_HHMMSS>_<first 8 chars of task ID>/
```

On the Lynx, `run_dir` is `run/navigation` under the deployment directory, so recordings are stored in:

```
<deployment_dir>/run/navigation/records/
```

`run/` is outside the sync scope, so deployment updates do not touch recordings.

## What each file contains

| File           | Contents                                                                                                                                        | Rate                                |
| -------------- | ----------------------------------------------------------------------------------------------------------------------------------------------- | ----------------------------------- |
| `meta.json`    | Task ID, goal, map, reference path length, start time, effective configuration                                                                  | Once                                |
| `state.jsonl`  | Localization, odometry, the three command stages (requested / safety-adjusted / sent to chassis), measured chassis velocity, gait, stop reasons | 10 Hz                               |
| `imu.jsonl`    | Acceleration, angular velocity, orientation (including heading), with receive time `t`/`mono` and sensor time `stamp_s`                         | Native IMU rate (100 Hz by default) |
| `scan.jsonl`   | 2D scan in metres, rounded to two decimal places                                                                                                | 2 Hz                                |
| `events.jsonl` | Planning/replanning, obstacle avoidance, gait waits, stop-reason changes, dropped-line counts                                                   | Events                              |
| `result.json`  | Final state and reason; **a missing file means the service exited abnormally**                                                                  | Once                                |

Every line carries `t` (Unix receive time) and `mono` (monotonic receive time). `imu.jsonl` also carries `stamp_s`, the sensor timestamp of the IMU message; `t` is when the navigation process received the message. Both are kept so that “the sensor did not publish” can be distinguished from “the process did not receive or dropped the record”. Use `mono` for replay alignment; it is unaffected by system clock synchronization.

IMU subscription uses a dedicated callback group and a deeper best-effort queue instead of sharing the default callback group with the cloud preview, costmap and other work; this keeps a 100 Hz IMU from losing whole stretches while the process handles point-cloud parsing and other heavy work.

`state.jsonl` example:

```json
{"t":1764138601.53,"mono":1723.42,"kind":"state","task":"navigating",
 "pose":{"x":12.3,"y":-4.5,"yaw":1.2},"odom":{"x":12.1,"y":-4.4,"yaw":1.19},"heading":1.19,
 "cmd":{"v":0.35,"w":0.05},"safe":{"v":0.35,"w":0.05},"out":{"v":0.30,"w":0.05},
 "actual":{"v":0.29,"w":0.04},"chassis":{"gait":12290},"blockers":[]}
```

`pose` is the localization output, `odom` is odometry and `heading` is the fused heading in radians; comparing the three shows whether jitter comes from localization, heading or the chassis.

`raw_imu_yaw_deg` stores the raw IMU angle. `navigation` uses the same state as the map information panel and includes the current action, path obstruction status and blocked point, next tracking point, goal heading error, waypoint distance, current reference-segment deviation, time spent waiting for a route, and the reason, count and time of the last path update. Distances are in metres and angles in radians; invalid values are `null`.

### Event types

`events.jsonl` records, in time order, “why the robot drove this way”; during review, read it first and then compare against `state.jsonl`.

| `event`        | When written                                                                 | Key fields                                                     |
| -------------- | ---------------------------------------------------------------------------- | -------------------------------------------------------------- |
| `plan`         | First feasible path planned and sent                                         | `path_m`, `revision`, `pose`                                   |
| `replan`       | A new path replaced the previous one (tracking goal sent again)              | `trigger`, `revision`, `old_path_m`, `new_path_m`, `lateral_m` |
| `obstacle`     | The sent path is blocked by the costmap inflation layer                      | `x`, `y`, `ahead_m`, `cost`, `path_m`                          |
| `blocked`      | No feasible path at all; stopped and waiting                                 | `reason` (the planner's wording), `attempts`                   |
| `unblocked`    | Replanning succeeded during the wait                                         | `waited_s`                                                     |
| `skip`         | A sampled point on the reference route was skipped because of an obstacle    | `index`, `x`, `y`                                              |
| `gait_request` | Request a gait change (flat road ↔ stairs)                                   | `target`, `actual`, `station_m`                                |
| `gait_wait`    | The reason for waiting for a gait change changed                             | `reason`, `attempts`, `waited_s`                               |
| `gait_ready`   | Chassis feedback confirmed the target gait                                   | `waited_s`, `actual`                                           |
| `gait_timeout` | Preparation or switching timed out (then stopped and the task failed)        | `reason`, `attempts`, `waited_s`                               |
| `gait`         | Measured chassis gait code changed                                           | `gait`                                                         |
| `blockers`     | Set of stop reasons changed                                                  | `reasons`                                                      |
| `navigation`   | Navigation action, path obstruction status or number of path updates changed | Same as `state.jsonl.navigation`                               |
| `stopped`      | Task ended; disk statistics written                                          | `outcome`, `reason`, `bytes`, `dropped`                        |
| `capped`       | A single recording reached its size cap; afterwards only state is recorded   | `limit_mb`                                                     |

`replan` has four `trigger` values: `obstacle` (path blocked), `recovery` (replanning after a localization correction), `guidance` (route window advanced) and `periodic` (other path changes or resumed tracking). These events record only paths that were actually sent; they do not record the per-second recomputation that kept the old path. Six seconds is not a fixed replanning period.

## What is not recorded

Raw 3D point clouds and depth images are not recorded (a 15-minute run would be tens of GB and more than ten GB respectively). If needed, run a separate `ros2 bag` process; keep it separate from the navigation process and do not add it to this feature.

## Configuration

Defaults for the `record` section of the navigation service configuration:

```yaml
record:
  enabled: true
  dir: records           # relative to run_dir
  state_hz: 10
  scan_hz: 2
  imu_enabled: true
  imu_topic: /wit_10axis/data
  max_run_mb: 64         # per-run cap; stop scans and IMU first when exceeded
  max_total_mb: 2048     # total directory cap; delete oldest when exceeded
  flush_s: 1
```

A 15-minute run is about 20 MB. Writing happens on a dedicated thread; it does not fsync and does not block control callbacks.

## Retrieval and review

```bash
scp -r "nvidia@10.29.1.4:<deployment_dir>/run/navigation/records/2026*" ./records/
python3 scripts/summarize_record.py records/<directory> --csv run.csv
```

The script reports duration, path length, localization-jump count, maximum/average speed, heading jitter, command-tracking error and a stop-reason ranking; `--csv` exports a 10 Hz aligned table that can be opened directly in a spreadsheet for plotting.

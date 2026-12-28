# RTAB-Map cost profiling

`scripts/profile_rtabmap.py` measures which RTAB-Map stages grow as a map grows. It replays a saved map's frames through a fresh `rtabmap` ROS node, so any `rtabmap.db` saved by `save_map` is a recorded input that can be replayed with different parameters.

## What it records

Per RTAB-Map iteration, from RTAB-Map's own `Info` statistics:

| Column                            | Source                                                                                   |
| --------------------------------- | ---------------------------------------------------------------------------------------- |
| `conversion`                      | ROS message conversion (`RtabmapROS/TimeMsgConversion`)                                  |
| `features_icp`                    | `Timing/Memory_update` + `Timing/Neighbor_link_refining`                                 |
| `loop_retrieval`                  | `Timing/Likelihood_computation`, `Posterior_computation`, `Hypotheses_*`, `Reactivation` |
| `graph`                           | `Timing/Map_optimization` + `Timing/Proximity_by_*`                                      |
| `grid_update`                     | occupancy-grid update (`RtabmapROS/TimeUpdatingMaps`)                                    |
| `publish`                         | map publication (`RtabmapROS/TimePublishing`)                                            |
| `db_io`                           | `Timing/Emptying_trash`, `Memory_cleanup`, `Forgetting`                                  |
| `total`                           | `Timing/Total`                                                                           |
| `nodes`, `wm`                     | last node id and Working Memory size                                                     |
| `rss_mib`, `db_mib`, `grid_cells` | RTAB-Map process RSS, database size, published grid width x height                       |

The stage columns are sums of RTAB-Map's own timers and stand for the named work only roughly: `Memory_update` covers more than feature extraction, the proximity timers include registration, and `publish` includes the statistics message. `Emptying_trash` is the time the database thread spent saving in the background, not time the iteration waited for it. `Timing/Total` ends before nodes are moved to Long-Term Memory, so `Forgetting` is not part of `total`.

Deskewing and the web UI run in other processes, which this script does not measure; measure the CPU time of those processes separately.

## Run

Inside the mapping image, with the saved map and the deployment's parameters (for example `ros2 param dump /rtabmap` from the running service):

```bash
docker run --rm --network none --cpuset-cpus 0,1 \
  -e HOME=/tmp -e RMW_IMPLEMENTATION=rmw_fastrtps_cpp -e ROS_DOMAIN_ID=91 \
  -v "$PWD:/work" --entrypoint bash robonix-mapping \
  -c 'source /opt/ros/humble/setup.bash && python3 /work/scripts/profile_rtabmap.py \
      /work/maps/office/rtabmap.db /work/profile-out --params-file /work/rtabmap-params.yaml \
      -p Rtabmap/MemoryThr=150'
```

`--network none` keeps the replay off the robot's ROS graph: the player publishes odometry, scans and TF. Before it starts RTAB-Map and the player, the script waits 3 s for discovery and refuses to start when it sees any other ROS node, hidden ones included. It checks once, at the start: a node that joins the graph later is not noticed. Pin the container to the cores the deployment gives Mapping; on a two-socket host use physical cores of one socket. `-p KEY=VALUE` overrides one parameter and may repeat; `MALLOC_ARENA_MAX`, `OMP_NUM_THREADS` and other environment settings are passed with `-e`.

For real-time replay with lidar, use the scan settings from the service that made the recording. If you set them by hand, enable `subscribe_scan` for stored 2D scans (`/scan`) or `subscribe_scan_cloud` for stored 3D scans (`/scan_cloud`). Set the other parameter to `false`. If RTAB-Map waits for the wrong scan topic, the player can reach the end of the recording before the profiler reports `RTAB-Map processed no frames`. Check `player.log` for the scan topic the player advertised.

The output directory holds `parameters.yaml` (the parameters the run used), `iterations.csv` (one row per iteration), `summary.md` (stage means over up to 200 iterations before each checkpoint, which are 100, 250, 500, 1000, 1500, 2000, 2500 and 3000 nodes, and at the end), the new `rtabmap.db`, and the logs: `rtabmap.log` and `player.log`, or `reprocess.log` in offline mode.

## Offline mode

`--offline` reprocesses every saved frame with `rtabmap-reprocess`. Use it when the comparison needs the entire recording. Real-time replay can skip frames, especially when the configuration cannot keep up with playback.

Offline, parameters come from the saved database, then `--params-file`, then `-p`. The run has no ROS graph, so `conversion`, `grid_update`, `publish` and `grid_cells` are not measured, and its memory figure is that of the reprocessing process, not of the service. Use the real-time mode for those.

## Reading the results

The player publishes at `--rate` (default 0.4 of recorded speed). The real-time profiler records iterations from RTAB-Map's Info messages. In one replay of a 3,001-frame recording at `--rate 1.0`, it recorded 976 iterations. Median iteration time was 0.24 s and the median interval between recorded frames was 0.60 s. In a separate replay, a subscriber observed different message counts on the RGB, depth, camera-info and scan topics. The cause of the difference is unresolved. Frame coverage can vary between runs. Compare two runs row by row, at the same `nodes` value. `nodes` is RTAB-Map's last node id, and ids can skip: a checkpoint is reached at the first iteration whose id is at or above it. CPU per iteration, which the summary prints, is the engine's CPU time between the first and the last iteration divided by the iterations between them; it moves with the number of iterations. A lost `Info` message gives the row before it the ROS-side stages of the wrong iteration. Lower `--rate` when the iteration count falls well below the player's frame count, and use `--offline` for a table that covers every frame.

The replay feeds the recorded odometry, which has no drift if it came from a simulator, so it does not show how a configuration affects loop-closure quality.

Repeatability was measured on one input: a 1500-frame recording of the simulated Go2, replayed without a Working Memory cap on two cores of an x86 server. Two runs, one after the other on the idle host, differed by about 3% in total iteration time at the 100-node checkpoint and by at most 1.1% at the 250-, 500- and 1000-node checkpoints. They agreed within 6% in CPU per iteration and within 7% in peak RSS, which depends on how glibc's arenas fill. Two runs made at the same time, each on its own cores, differed by a quarter at the 1000-node checkpoint. Run one replay at a time on an idle host.

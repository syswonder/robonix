# MuJoCo SRDL tests

These tests send RTDL plans to Executor in a Native MuJoCo Ranger Mini V3
and Piper deployment. They compare Sentinel reports with Nav2 status, map
poses, and ROS 2 odometry from the bridge.

## Run

Use a VM with the built Robonix packages and native bridge image. The runner
expects a sibling `mujoco-ranger-piper` deployment. Set `MUJOCO_DEPLOYMENT`
to select a different copy. The deployment needs `lab-env.sh`,
`robonix_srdl_manifest.yaml`, `sim/compose.vm-native.yaml`, and the generated
chassis gRPC stubs. The runner uses Docker Compose, system Python with
PyYAML, and the deployment's `.venv-codegen/bin/python`.

Run one of the following commands from the Robonix checkout.

    bash testing/mujoco_srdl/suite.sh direct
    bash testing/mujoco_srdl/suite.sh stub
    bash testing/mujoco_srdl/suite.sh live

| Group | What must happen |
| --- | --- |
| Direct, before | An odom-frame goal is denied. Nav2 has no run, the robot stays still, and the after rule emits no report. |
| Direct, after | A successful map-frame pose read reports the deliberately violated postcondition. |
| Direct, while | Navigation starts outside the boundary, moves, and is canceled by the distance requirement. Nav2 reaches CANCELED and the robot settles within 0.35 m of the goal. |
| Stub | A local chat completions endpoint classifies live poses. It returns null once outside the boundary. Monitoring continues and an inside result stops navigation. Two more plans verify that an invalid enum and HTTP 502 each produce their own evaluation error before dispatch. |
| Live | The configured model receives the map poses and goal. Its inside classification must stop navigation within the same measured boundary. |

For live mode, export `SENTINEL_SUMMARIZE_BASE_URL`,
`SENTINEL_SUMMARIZE_MODEL` and `SENTINEL_SUMMARIZE_API_KEY` in the VM shell.
The direct and stub groups need no model credentials. Run `suite.sh all`
for all three groups or `suite.sh all --local` for direct and stub. Selecting
live without its settings records a skip and exits nonzero.

Start from the default `scenesmith_room_030` pose with the deployment ports
available. Close the simulation before running the headless suite so each
group starts a fresh scene. To test another reachable map-frame goal, use
the single-run entry point with x, y, and yaw.

    bash testing/mujoco_srdl/run.sh 4.783 1.436 1.0472

The goal must start at least 0.48 m away. Add `--summarize` or
`--summarize-live` before the coordinates to select a model. A single run
can reuse an idle simulation and stops the components it started.

## Viewer and results

Log in to the desktop of the VM running MuJoCo. To watch several groups,
add `--viewer` to the suite command. It resets the scene before each group
and leaves the last scene open. Use these commands to watch a single run.

    bash testing/mujoco_srdl/viewer.sh
    bash testing/mujoco_srdl/run.sh

Use `viewer.sh --reset` to restart the container and discard its current
simulation state.

The suite prints the path to `report/suite.*/summary.md`. Each run records
component logs, a case summary, RTDL events in `timeline.jsonl`, and samples
in `odometry.jsonl`. Stub runs also record the model responses in
`model.jsonl`. The timelines use the VM monotonic clock.

## Run without a simulator

    cargo test --locked -p robonix-sentinel --lib
    cargo test --locked -p robonix-executor --bin robonix-executor srdl_summarize_stops_a_running_async_call

The Executor test uses a loopback provider and model to check cancellation
after a violated requirement or a model error.

# Chronos

The `robonix-chronos` Linux daemon exposes `quality`, `conversion_models` and `reference_time` snapshot streams, the `observe_device_timestamp` RPC, and the shared Driver lifecycle. Discover contracts through Atlas and connect with generated stubs. Streams start from the latest cache; slow consumers receive current values instead of an unbounded backlog.

Fitted rates outside the signed coefficient range are rejected, including a floating-point rate that rounds to the exclusive upper boundary.

Refreshing a new generation preserves retained models from earlier generations; their freshness cannot be computed from the new observations.

A strictly newer reference generation clears `Fault` to `Reset` and replaces its diagnostic reason. A retained model becomes `Unsynced` with its old generation identity until refitting. Equal-generation updates are idempotent, and reference availability recovery preserves `Fault`.

Outlier checks include the configured drift allowance over steady time since the last accepted observation, so permitted rate changes and observations within holdover uncertainty can update the model. Larger residuals remain rejected.

`ChronosConfig::from_yaml()` parses and validates explicit direct/affine domain configuration, timestamp units, quality limits and observation policy. Configuration describes collection but does not start it. Linux clock types are re-exported from `robonix-chronos-clock`.

`QualityRuntime::start(chronos)` runs periodic quality evaluation on an owned worker. Read failures retain historical diagnostics and mark data unavailable; recovery clears the failure. Call `stop()` to join the worker. The library does not require Atlas, gRPC or ROS.

Start Atlas, then run `cargo run -p robonix-chronos -- --atlas 127.0.0.1:50051 --listen 127.0.0.1:50094`. `--config` loads Chronos YAML and `--config-json` supplies inline configuration. `--provider-id`, `--log`, and `ROBONIX_ATLAS` select identity, logging and discovery. Linux system time is the default reference. Submit device timestamps over gRPC to fit and stream conversion models.

Select `core.reference.kind: ros_time` to follow ROS `/clock`. The reader needs an environment with `rclpy` and `rosgraph_msgs`. Chronos runs it with `python3` by default. To use another interpreter, set `reference_reader_command` in the process startup configuration and use `{script}` for Chronos's temporary script path. A container command must be able to read that same path or run a copy of `reference_ros.py` already installed inside the container. Keep stdin attached with `docker exec -i` so daemon exit stops the reader.

The reference stream accepts zero and holds the last sample while the publisher is present and simulation pauses. The reader marks the clock unavailable when it detects publisher loss. Recovery after detected loss or a backward jump starts a new generation. Consumers use generated gRPC stubs to subscribe. The Python SDK subscriber retries failed Atlas channel cleanup before opening another channel. Wall time and process deadlines continue to use the local clocks.

Automatic device collection is disabled by default. Set `chronos.collect_observations: true` and the collection domains in the process startup configuration to run configured `strategy.observation.query` adapters. Also set `chronos.collect_ros_observations: true` to collect configured ROS streams. Domains with capability bindings wait for their providers to become active in Atlas. Standalone query domains can omit capability bindings. Chronos releases the collector processes and channels at deactivation.

`chronos_query.py` defines the hardware query adapter. Its `read()` returns the raw device ticks and the reference and steady clock readings taken before and after the query. See `examples/query_adapters/` and `examples/minecraft-camera.yaml`.

INIT constructs the runtime, ACTIVATE starts publication, DEACTIVATE ends existing streams, and SHUTDOWN joins workers and closes the server. Shutdown and communication budgets use real time. Snapshot quality retains read failures instead of inventing timestamps.

Observation requests can read the active state concurrently. Chronos returns `RESOURCE_EXHAUSTED` when 64 observations are already outstanding, the queue is full, or sampling cannot acquire the clock lock. Chronos rejects observations from the 64 most recently retired sessions per domain. Older IDs fall out of the window, so producers must stop sending from a retired session.

Pilot discovers `robonix/system/chronos/get_wall_time` through Atlas. Executor calls it over MCP at `/mcp` on the same listener as gRPC. The capability takes no arguments and returns `datetime` in RFC 3339. Chronos uses the host time zone unless `TZ` is set in its environment. The call returns an error if Chronos is inactive or cannot read the time or resolve its time zone.

Run `cargo test -p robonix-chronos`; `grpc_process` launches a separate daemon and exercises discovery, observation submission, repeated stream delivery and lifecycle shutdown. Rebuild stubs from the Chronos contracts and message IDL before connecting.

Run the collector tests with `cargo test -p robonix-chronos --test collector_process` and `python -m unittest discover -s system/chronos/tests -p test_collector.py`. Source a ROS environment with `rclpy` and `sensor_msgs`, then add `-- --include-ignored` to the Cargo command to run the ROS process tests too.

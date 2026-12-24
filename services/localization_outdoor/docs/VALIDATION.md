# Independent Robonix runtime validation

2026-11-05. This run did not connect physical hardware, did not change the existing web demo on port 19865, and did not implement a Scene frontend.

## Passed

- 10 tests for the G70 primitives, 7 for the WIT primitives, 8 for the localization service and 26 for the navigation service, **51 in total**.
- A real `rbnx build -f robonix_manifest.yaml` built five packages: virtual inputs, G70, WIT, localization and navigation; this was not merely an import check.
- A real `rbnx boot` brought up **Atlas + Soma**; Soma managed INIT/ACTIVATE for the three primitives, rbnx managed the lifecycle of the localization and navigation services, and input/output capabilities were discovered and connected through Atlas.
- The real G70 and WIT primitive drivers read **synthetic PTY bytes** (GGA/RMC/GST, 0x51/0x52/0x53); the primitives were not skipped to fabricate Odometry directly for the localization service.
- The localization service independently produced Odometry/TF/status, and the navigation service independently executed reference routes submitted over gRPC using NavFn/DWB.
- Validation completed: arrival and stop, cancellation, measured gyro still being usable for stopping when the attitude frame stream was interrupted, recovery after a fault, and success of a new task. The final virtual speed was zero.
- After a normal shutdown, no leftover processes tagged by this round required a final forced kill. The test still keeps a fallback cleanup by unique run tag and never kills processes by generic ROS process names.

The raw report summary and final state are in `validation/independent-stack.json`, and source fingerprints are in `validation/source-manifest.json`.

## Boundary with the old repository

The tests ran in a new container that mounted only the two primitive repositories, the localization repository, the navigation repository and the Robonix SDK; the old outdoorNav workspace was not mounted. The running code did not import `outdoornav` or `outdoornav_ros`.

The tests did not need the original scene bundle, map generator, old UDP serial forwarder or old localization node. The map origin, sensor mounting and dynamic map size are all explicit in the deployment configuration. The original frontend remains as a temporary business demo and is not part of this independent runtime chain; subsequent Scene work only needs to consume the localization and navigation contracts.

## Integration issues fixed

1. Simulated primitive startup must not assume the framework always provides `RBNX_PACKAGE_ROOT`; resolve the package root from the startup script itself.
2. The selected framework uses namespace Drivers; provide a compatibility manifest for the two existing primitives, and have the new localization service explicitly declare a single Driver kind to avoid "registered successfully but INIT never ran".
3. The independent ROS attitude and gyro streams have a slight receive-time ordering difference, so the old UDP "same instant" assumption cannot be carried over; preserve the original times and pair them within the existing IMU time window with a bound, without fabricating timestamps.
4. Standard messages and RTK status arrive asynchronously across topics; cache and pair them by the header timestamps provided by the primitives, and do not treat different measurements as the same frame; a repeated receiver UTC does not refresh a measurement.
5. The pre-initialization HTTP port check allows normal TIME_WAIT reuse but still rejects existing listeners, avoiding reporting "closed connection" as "service already running".

## Hardware conditions not yet validated

- Whether real G70 hardware outputs RMC/GST; if not, velocity or position covariance will not be fabricated, and device settings will not be modified automatically.
- RMC ground speed is not proven to be Doppler-derived; it has no speed-accuracy field. The speed error bounds used in testing apply only to virtual inputs and are unconfirmed for the deployment default.
- The actual WIT mounting rotation, north correction, attitude accuracy, and whether the device currently outputs the required frames still need to be measured on the deployment.
- Real NTRIP/RTCM connections, serial port permissions, real lidar, body TF and chassis output were not accepted in this round.

What passed here is "a virtual run fully managed by Robonix and independent of the old repository", not physical-hardware navigation acceptance.

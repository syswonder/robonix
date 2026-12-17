# Robonix Unitree A2 deployment scaffold

Robonix runs locally. The external mapping/navigation service is expected to start and own the LiDAR, chassis and related hardware drivers. This project must not start duplicate device drivers or connect a second motion controller.

## Current contents

- `robonix_manifest.yaml` is a placeholder deployment manifest with no driver primitives enabled.
- `packages/a2_description/` contains the Unitree A2 URDF and meshes, along with the upstream BSD-3-Clause notice. It is currently reference data. Its sensor transforms must be checked against the physical A2 before any TF publisher uses it.
- `packages/a2_chassis/` contains an optional SDK2 read-only state monitor for diagnostics. It does not call motion APIs and is not enabled by the deployment manifest. It is not required when the external service provides chassis state.
- `config/a2_topics.yaml` records a provisional SDK state topic. External service topic names and interfaces have not yet been supplied.
- `scripts/check_scaffold.sh` performs offline file and motion-call checks.

## Not implemented yet

There is no A2 ROS driver, LiDAR driver, chassis driver, ROS description/TF publisher, odometry bridge, navigation client, `/cmd_vel` consumer, or external-service connector in this project. The navigation service and the Robonix-side integration contract still need to be defined.

## Integration direction

Once the external service is available, identify its ROS domain/transport, topic and service names, message types, frame IDs, QoS, timestamps, and lifecycle. Then make Robonix a client of those interfaces. Keep one owner for motion commands. If the external service owns the chassis driver, any Robonix navigation request should pass through that service's agreed API, rather than starting a local A2 SDK chassis driver.

The optional state monitor can be built with `UNITREE_SDK2_DIR` and run manually for diagnostics only. It is not part of normal startup and should only be used when needed to verify direct SDK state access.

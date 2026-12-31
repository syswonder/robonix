# DH PGI gripper

This Linux primitive owns a dedicated PGI Modbus RTU line. It commands the gap between the gripping faces in metres and reports the measured gap, contact, motion and seven raw registers. The Nova5 deployment can name the instance `nova5_gripper`. See [CAPABILITY.md](CAPABILITY.md) for units and command results.

## Build and offline tests

Prepare the [build inputs](../../_shared/README.md) and run these commands from the Robonix root. The PGI needs no mesh archive.

```sh
rbnx validate primitives/gripper/dh_pgi
rbnx build -p primitives/gripper/dh_pgi
cd primitives/gripper/dh_pgi
rbnx-build/venv/bin/python -B -m pytest -p no:cacheprovider -q tests
```

The build uses the workspace API, `nova5-support[pgi]` and the [device guard](../../_shared/robonix_device_guard.py). PySerial 3.5 is the only additional device dependency.

The tests exercise all six interfaces over a Unix socket with a simulated serial connection and a separate arm lock. The Nova5 skill tests cover cross-process operation with a simulated V4 controller. See the [Nova5 hardware results](../../../robots/dobot-nova5/README.md#hardware-results) for measured contact positions.

## Installation

Check the wiring, contact sensor, load retention and stopping behavior during commissioning.

The defaults describe the PGI-140-80-W-S with the Nova5 fingertips. Verify the clear gap at positions 0, 500 and 1000 and check linear travel before enabling motion. The defaults correspond to 0, 40 and 80 mm. Supply measured endpoints in metres for other fingertips. The driver accepts a span of at least 1 mm within 0 to 80 mm. Restart after changing the fingers or configuration.

Set `serial_port` to an absolute stable path on a dedicated line. Verify the address, baud rate and installed device before activation. Activation opens the port exclusively and reads registers. Activation and status queries never move the jaws or change settings.

The Nova5 skill calls `gripper/dh_pgi/prepare` at the start of `pick`. A standalone client can call the same capability explicitly with the current session ID from `gripper/dh_pgi/status`. Clear the entire jaw travel before preparation. Normal initialization can move the fingers before the configured force and speed take effect. The primitive initializes only an uninitialized gripper, updates only mismatched setpoints and verifies the result. Preparation requires motion and opening permission.

Use the following optional `gripper` section in the installation JSON. Each omitted field takes the default shown here. The same fields in [config.spec](config.spec) can pin deployment values. They must agree with the installation, including defaults, so the installation digest covers the parameters used for shared commands.

```json
{
  "gripper": {
    "baudrate": 115200,
    "slave_id": 1,
    "force_setpoint_percent": 20,
    "speed_setpoint_percent": 1,
    "min_opening_width_m": 0.0,
    "max_opening_width_m": 0.080
  }
}
```

Point `calibration_config` to an absolute path to a regular JSON file owned by the runtime user or root, without group or other writes. The primitive checks the exact file before dispatch and again before the serial write. Position writes require explicit permission in both that file and the primitive settings. Opening needs additional permission. Both primitive switches default to false.

### Independent PGI

See the [single-primitive deployment](../../_shared/README.md#standalone-deployment), [offline Atlas and Soma test](../../_shared/README.md#atlas-and-soma-offline-test) and [standard client example](../../_shared/README.md#calling-a-capability).

For a dedicated PGI line without a task owner, set `require_task_owner=false` in the primitive settings. The private permission file uses a top-level `motion_enabled` boolean. Do not combine it with a shared `motion` section. If you omit `gripper`, supply device settings in the primitive configuration. Start with this read-only example.

```json
{"motion_enabled": false, "max_travel_raw": 20}
```

No camera calibration, arm speed, workspace, TCP, Dobot SDK or arm process is required. A standard gRPC `Channel.call` on `robonix/primitive/gripper/move` takes an absolute `opening_width_m` in metres. With default fingertips at 0.040 m, the smallest closing step requests 0.03992 m. See [command limits and feedback](CAPABILITY.md). An existing owner still blocks ordinary writes. If another arm shares the workspace, arrange mutual exclusion and independent stopping provisions before commissioning. An unrelated controller does not acquire these locks automatically.

### Nova5 deployment

Keep `require_task_owner=true` and use the same installation file as the arm. This path requires explicit motion permission, finite workspace bounds and TCP settings. A PGI-only permission file cannot authorize this path. The gripper checks its own speed setpoint. The arm and the skill check the flange speed.

## Command checks

Set `max_travel_raw` in the private installation JSON to the verified maximum change in either direction for a single position command. It accepts integers from 1 to 1000. One tick is 1/1000 of the measured span. Omitting the field preserves the existing defaults of 20 ticks for standalone clients and 1000 for managed tasks. The limit does not restrict initialization travel. Check the entire travel before dispatch. The PGI can stop on contact before reaching the target. Canceling an accepted write cannot stop the jaws. The driver logs each register sample acquired during the command as `PGI feedback` with its acquisition time in nanoseconds.

An owned command must include one `x-robonix-gripper-session` from the latest PGI status and one `x-robonix-config-sha256` with the lowercase SHA-256 of the exact installation JSON bytes, in addition to the task ID. An owned command in a shared installation also requires `x-robonix-arm-session`. The gripper checks the arm lock, session and configuration on entry and again after syncing `pending`, before the serial write. Activation takes the operation lock while clearing the old session. Rebuild the cooperating packages after a shared guard change.

## Coordination and recovery

All cooperating processes for one robot must run as the same user and share one persistent local `operation_dir` with mode 0700. The PGI holds `gripper.lock` while connected. The arm holds `arm.lock`. Both use a nonblocking exclusive flock on `operation.lock` across dispatch and outcome verification. A PGI command keeps this lock after the RPC acknowledges dispatch. During observation the worker serves fresh readings to waiting clients. The arm can still read its own feedback. PGI reads may report busy during an arm command.

By default the local task writes a private `owner` file under the operation lock. Each command must carry exactly one matching `x-robonix-task-id` metadata value. Use 1 to 128 ASCII letters, digits, dots, underscores or hyphens and an optional trailing newline in the file. A standalone configuration with `require_task_owner=false` still enforces an existing owner. This coordinates trusted clients on one host. It cannot prevent direct access by unrelated software or replace a physical emergency stop.

A failed initial port open without a load or task leaves the arm available. A failed idle read with no known load or pending operation fails that request. A setpoint mismatch blocks position commands. Use `prepare` when the empty jaws are idle at their target in IO mode 0. The next request reads the registers again, even after a previous step succeeded.

During a write the worker holds `pending` through observation. A missing acknowledgement fails that request. The driver uses fresh register values to verify the original write without repeating it. An unresolved write remains pending until the driver confirms its result. Communication loss while holding, cancellation during transmission and failed stop confirmation still block the session. Deactivation waits for the observer, checks stopped feedback and closes the port. There is no automatic retry, release or PGI fault reset.

With task ownership enabled, only live locks on `pending`, `arm.unconfirmed` or `gripper.unconfirmed` block a new task. The skill checks the current state of both devices. Standalone installations still require review of unresolved markers. Verify any uncertain load and controller state before a new request.

A new connection starts a new session. The task must request fresh feedback and verify object retention. A contact anomaly alone reports an error without recording a failed stop. Status 3 confirms neither contact nor stopped jaws. A later explicit opening requires current status 1 or 2 and the normal permission, position and direction checks. In standalone mode with a shared arm, `pending` also prevents independent arm motion until the PGI provides valid feedback again. There is no continuous background monitor between requests.

# Build dependencies for Dobot Nova and DH PGI

Use Linux, Git, Python 3.12, uv and Robonix binaries built from the same checkout. Run the examples from its root. Set `NOVA5_PYTHON` if you need to select a specific Python 3.12 interpreter.

```bash
git submodule update --init -- capabilities/lib/common_interfaces capabilities/lib/rcl_interfaces capabilities/lib/unique_identifier_msgs
rbnx setup
```

The [checkout script](checkout_support.sh) fetches [nova5-support v0.3.0](https://github.com/mikequ95/nova5-support/releases/tag/v0.3.0) from GitHub and verifies the Git tree before each build. Each package installs its own dependencies. The arm also installs the [Dobot SDK](https://github.com/Dobot-Arm/TCP-IP-Python-V4/tree/55ec1ec82201aaf2e6d54aa47b6272bbaa14c815). The first build needs GitHub and PyPI access.

Leave `NOVA5_SUPPORT_SOURCE` unset to use the published tag. The four packages share the Git cache under `${XDG_CACHE_HOME:-$HOME/.cache}/robonix/nova5-support`. Set `UV_OFFLINE=1` to rebuild with the cached tag and Python dependencies.

For a local build, set `NOVA5_SUPPORT_SOURCE` to the absolute path of a support checkout. The script snapshots the working tree in a temporary Git index and checks it against the same pinned tree ID.

Each package runs `rbnx codegen` with its runtime interpreter and the versions pinned by `robonix-api[codegen]`. The CLI checks the generated Protobuf modules. The build then imports the gRPC contract module and the driver without starting it. Only the wrist camera and pick-and-return skill import the generated MCP modules. The virtual environment and generated files stay under the package's `rbnx-build` directory.

Run the support tests separately from the four component environments. Use a fresh virtual environment for the calibration and packaging extras.

```bash
stage=$(mktemp -d)
bash primitives/_shared/checkout_support.sh "$stage"
support="$stage/nova5-support"
uv venv --python 3.12 "$support/.venv"
uv pip install --python "$support/.venv/bin/python" "$support[test]"
"$support/.venv/bin/python" -B -m pytest -q -p no:cacheprovider "$support/tests"
```

## Standalone deployment

Build just the [Dobot Nova arm](../arm/dobot_nova/README.md) or the [DH PGI gripper](../gripper/dh_pgi/README.md). Keep the Robonix checkout, this shared directory and the selected package together. Each package has its own environment. Neither needs the other primitive, a camera, a mesh, a model key, a checkerboard or a pick task.

Use one of the following entries in the deployment's `primitive` list. Choose a unique instance name. Reference that name as `provider_id` in the exports of the corresponding component in `soma.yaml`. List the exact capability paths from its package manifest. Use the installation's own URDF and link names. A package manifest alone describes the package and does not configure a robot.

```yaml
primitive:
  - name: independent_arm
    path: ${ROBONIX_SOURCE_PATH}/primitives/arm/dobot_nova
    config:
      calibration_config: /path/to/private/arm.json
      operation_dir: /path/to/private/operations
      require_task_owner: false
      motion_enabled: false
```

```yaml
primitive:
  - name: independent_gripper
    path: ${ROBONIX_SOURCE_PATH}/primitives/gripper/dh_pgi
    config:
      calibration_config: /path/to/private/pgi.json
      operation_dir: /path/to/private/operations
      serial_port: /path/to/dedicated/serial-port
      require_task_owner: false
      motion_enabled: false
      enable_opening: false
```

Replace all paths before deployment. Use absolute paths and a persistent operation directory owned by the runtime user with mode 0700. Use the same directory for cooperating devices. Keep task ownership enabled in the Nova5 pick deployment. Disabling the owner requirement for an independent installation leaves permissions, existing owners, operation locks and unresolved stop markers in force.

## Atlas and Soma offline test

Run either line from the Robonix root after building that package. Put matching `rbnx`, `robonix-atlas` and `robonix-soma` binaries on `PATH`. Use a local Robonix configuration for this checkout. No running deployment is needed.

```sh
primitives/arm/dobot_nova/rbnx-build/venv/bin/python -B primitives/_shared/tests/standalone.py arm
primitives/gripper/dh_pgi/rbnx-build/venv/bin/python -B primitives/_shared/tests/standalone.py gripper
```

Each invocation starts a private Atlas and Soma on loopback with a temporary single-primitive deployment. The temporary start script substitutes the simulated V4 controller or Modbus port. The test uses the package's real manifest, driver and generated interfaces. It waits for Soma to activate the only primitive, then discovers each capability through Atlas and calls it from a separate client. The simulated PGI starts uninitialized. The client explicitly prepares it and checks a configured travel limit of 500 ticks in both directions, including rejection at 501 ticks. The temporary URDF and permissions are test inputs only.

## Calling a capability

Set the Atlas address as `host:port` in `ROBONIX_ATLAS`. Load the standard contracts and the package's `capabilities` directory in Atlas. Make the package's generated Python modules available to the client. From a registered client on the same host, select the active instance by ID. The following example reads a PGI measurement. `consumer_id` is the registered client ID.

```python
from robonix_api import ATLAS, LifecycleState, Transport

(provider,) = ATLAS.query_primitives(id="independent_gripper")
if provider.state != LifecycleState.ACTIVE:
    raise RuntimeError("PGI is not active")
contract = "robonix/primitive/gripper/get_state"
cap = ATLAS.find_unique_capability(
    provider_id=provider.id, contract_id=contract, transport=Transport.GRPC
)
with ATLAS.connect_channel(
    consumer_id=consumer_id, provider_id=cap.provider_id,
    contract_id=contract, transport=Transport.GRPC,
) as channel:
    result = channel.call({}, timeout=4)
    if not result.ok:
        raise RuntimeError("PGI measurement failed")
```

For the arm, select `independent_arm` and `robonix/primitive/arm/end_pose`. Read `next(channel.call({}, timeout=4))` inside the context manager because the response is a stream. Close the channel before opening another. The example timeout applies to reads. A client timeout during a write leaves the device outcome uncertain. Check device state before any further command.

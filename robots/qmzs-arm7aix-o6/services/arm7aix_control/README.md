# arm7aix_control

Robonix MCP control service for the seven-axis ARM7AIX robot arm. Wraps the `arm7aix_controller` primitive's ROS 2 topic interface and canonical `robonix/primitive/arm/enable` RPC as tools callable from Pilot / `rbnx chat`:

```
rbnx chat ──MCP──> arm7aix_control ──ROS 2 topics / arm/enable RPC──> arm7aix_controller ──U2CAN──> robot arm
```

## Tools

`move_joint` / `move_pose` / `enable_joints` / `disable_joints` / `get_state`; the contracts are defined in `capabilities/` and the implementation is in `arm7aix_control/main.py`. `move_joint` / `move_pose` wait for feedback to converge (or `motion_timeout_sec` to expire) before returning `reached` / `timed_out` / `final_positions`. See [CAPABILITY.md](CAPABILITY.md).

## Build / start

Driven by the deployment entry point (which lists this package under `service:` in `robonix_manifest.yaml`):

```bash
cd /path/to/arm7aix_robonix
./build.sh    # codegen the MCP contracts for this package
./start.sh    # boot the whole stack (including this service)
```

Standalone debugging:

```bash
rbnx start -p services/arm7aix_control --endpoint 127.0.0.1:50051
```

## Safety

- The tools only publish messages, call the canonical enable RPC, and cache feedback; limit checking, planning, and fault protection all live in the primitive. Do not drive the motors directly, bypassing the primitive.
- `move_joint` / `move_pose` start moving the arm immediately; make sure the workspace is clear of people and obstacles before calling them.
- `disable_joints` removes holding torque and the arm may fall; it is not a hardware emergency stop.
- On site, set `dry_run: true` first to test the tool path end to end, then switch it to `false` once confirmed.

# BeingBeyond D1 EDU head-arm primitive

_[Chinese](./README_zh.md)_

`robonix.primitive.beingbeyond.d1_edu.arm` — Robonix primitive for the BeingBeyond **D1 EDU** head-arm: head yaw/pitch plus a six-axis arm on one serial link. It talks to the `beingbeyond_d1_edu_sdk` directly, with **no ROS backend**. Cartesian poses are solved with the SDK's local IK and re-verified by FK; there is no collision planner.

## Capabilities

This package owns its interface: the contracts and IDLs live in `capabilities/` (`robonix/primitive/beingbeyond/d1_edu/arm/*`), not in the standard `arm` family, because the EDU head-arm shares one serial link for head and arm.

| Contract                 | Transport | What it does                                               |
| ------------------------ | --------- | ---------------------------------------------------------- |
| `.../arm/info`           | gRPC      | joint names, count and model tag of this provider          |
| `.../arm/get_state`      | gRPC      | read the six arm joint positions/velocities                |
| `.../arm/move_joint`     | gRPC      | absolute joint-position command (radians)                  |
| `.../arm/move_pose`      | gRPC      | EE pose (link0 frame, metres/radians) via IK + FK re-check |
| `.../arm/get_head_state` | gRPC      | read head yaw/pitch                                        |
| `.../arm/set_head`       | gRPC      | head yaw/pitch command, blocking with a settle timeout     |

The lifecycle `driver` contract is provided by the framework's shared `robonix/lifecycle/driver`; this manifest does not declare one.

## Deployment

Reference the package from a robot deployment manifest by `path`:

```yaml
primitive:
  - name: d1_arm
    path: ${ROBONIX_SOURCE_PATH}/robots/beingbeyond-d1-edu/primitives/head_arm
    config:
      dev: /dev/ttyUSB0
```

`ROBONIX_SOURCE_PATH` is the Robonix source root on the robot. The keys under `config` are the per-robot settings; every key and its default is listed in `config.spec`.

## Configuration

Fields, units, defaults and failure conditions are in `config.spec`. The essentials:

- `dev` (default `/dev/ttyUSB0`) — serial device of the head-arm link; prefer a stable `/dev/serial/by-id/...` path.
- `baudrate` (default `1000000`) — must match the controller firmware.
- `urdf_path` (default empty = the URDF shipped with the installed EDU SDK) — used for joint limits and IK/FK.
- `default_vel_rad` / `default_acc_rad` (rad/s, rad/s²) — motion profile for streaming commands; `activate_vel_rad` / `activate_acc_rad` apply only to the single start-up activation move.
- `ik_pos_tol` / `ik_rot_tol`, `pos_tol_deg` / `vel_tol_deg_s`, `wait_timeout_s` — tolerance knobs for the FK re-check and arrival/settle checks.

## Dependencies and permissions

- An aarch64 host running Linux with Python 3.10, `uv` on `PATH`, and Robonix installed with this clone registered (`rbnx setup`). The SDK ships only as a cp310 aarch64 wheel, so the build stops with an error on any other host.
- The BeingBeyond D1 EDU SDK. `scripts/fetch_sdk.sh` downloads the SDK wheel (version 0.2.0, MIT license) and its dependency lock file from [BeingBeyond/Beingbeyond_D1_edu_nx](https://github.com/BeingBeyond/Beingbeyond_D1_edu_nx), pinned to commit `e6e75b6`, and verifies both by SHA-256. The download goes straight to GitHub and honours the usual `HTTPS_PROXY` environment variable. The files are cached under `~/.cache/robonix/assets` and reused by later builds.
- Serial permission: the user must have access to `dev` (for example the `dialout` group or a udev rule).
- `scripts/build.sh` creates the environment from `python3.10`; set `D1_ARM_PYTHON` to another 3.10 interpreter.

`scripts/build.sh` creates the environment under `rbnx-build/venv` and installs the SDK's lock file, the SDK, `robonix-api` and `requirements.txt`; nothing needs to be installed by hand.

## Build and run

```bash
bash scripts/build.sh      # fetch the SDK, create rbnx-build/venv, install dependencies, generate bindings, compile and import check
bash scripts/start.sh      # needs a running Atlas; normally started by rbnx boot from a deployment manifest
rbnx caps -v | grep d1_edu # check the 6 capabilities and the provider is ACTIVE
```

`CMD_ACTIVATE` performs a single slow activation move (`[0, -60, 60, 0, 0, 0]` deg arm, head held). Shutdown is handled by the Driver's `CMD_SHUTDOWN`: `on_shutdown` runs the SDK homing sequence and then closes the robot, releasing torque and the serial link. There is no cleanup beyond that, so no `scripts/stop.sh` is provided.

## Safety

- **IK convergence gate**: `move_pose` dispatches **only** when the SDK's IK converges and the FK re-check shows a position error ≤ `ik_pos_tol` (default 0.01 m) and an orientation error ≤ `ik_rot_tol` (default 0.1 rad). Otherwise it returns `ok=false` with the measured error and **nothing is sent**. The returned `position_error` is the FK-verified residual of the accepted solution, not a measured arrival.
- A successful `move_*` call means the command was **sent**, not that the arm arrived; check `get_state` against the tolerances when it matters.
- Targets are validated against the URDF joint limits before dispatch and rejected (never clamped); non-finite values are rejected.
- Do the read-only checks first (`info` / `get_state`) before commanding motion.
- There is no collision planner, table-clearance check or software e-stop; keep the operator's hand on a real stop condition.

## Layout

```text
package_manifest.yaml   config.spec   requirements.txt
README.md   README_zh.md
scripts/{build.sh, start.sh, fetch_sdk.sh}
d1_arm/{__init__.py, main.py}
capabilities/{primitive/arm/*.toml, lib/d1_edu_arm/srv/*.srv}
```

## License

MulanPSL-2.0

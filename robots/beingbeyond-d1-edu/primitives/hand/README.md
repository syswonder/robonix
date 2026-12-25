# BeingBeyond D1 EDU dexterous-hand primitive

_[Chinese](./README_zh.md)_

`robonix.primitive.beingbeyond.d1_edu.hand` — Robonix primitive for the BeingBeyond **D1 EDU** six-axis dexterous hand. It uses the **standard hand contracts** from the Robonix source tree, plus two package-local extensions for joint state and tactile reading, and talks to the DexHand SDK CAN link directly, with **no ROS backend**.

## Capabilities

| Contract                                                | Transport | What it does                                                    |
| ------------------------------------------------------- | --------- | --------------------------------------------------------------- |
| `robonix/primitive/hand/driver`                         | gRPC      | lifecycle (`CMD_INIT` / `ACTIVATE` / `DEACTIVATE` / `SHUTDOWN`) |
| `robonix/primitive/hand/info`                           | gRPC      | axis names and metadata                                         |
| `robonix/primitive/hand/move_joint`                     | gRPC      | axis-level position control, normalized `[0, 1]`                |
| `robonix/primitive/hand/set_joint_speed_limits`         | gRPC      | per-axis speed ceilings, normalized `[0, 1]`                    |
| `robonix/primitive/hand/set_joint_torque_limits`        | gRPC      | per-axis torque ceilings, normalized `[0, 1]`                   |
| `robonix/primitive/beingbeyond/d1_edu/hand/get_state`   | gRPC      | read the current axis positions (package-local IDL)             |
| `robonix/primitive/beingbeyond/d1_edu/hand/get_tactile` | gRPC      | five-finger 40-cell tactile matrix (package-local IDL)          |

The six axes are `thumb_cmc_pitch`, `thumb_cmc_yaw`, `index_mcp_pitch`, `middle_mcp_pitch`, `ring_mcp_pitch`, `pinky_mcp_pitch`. Positions, speeds and torque limits are **normalized `[0, 1]`**, not radians or newtons. `get_tactile` returns the SDK's raw matrix (missing cells are `-1`); the readings are not forces in newtons, and one contact reading does not prove a grasp.

## Deployment

Reference the package from a robot deployment manifest by `path`:

```yaml
primitive:
  - name: d1_hand
    path: ${ROBONIX_SOURCE_PATH}/robots/beingbeyond-d1-edu/primitives/hand
    config:
      hand_type: right
      can_iface: can0
```

`ROBONIX_SOURCE_PATH` is the Robonix source root on the robot. The keys under `config` are the per-robot settings; every key and its default is listed in `config.spec`.

## Configuration

Fields, units, defaults and failure conditions are in `config.spec`. The essentials:

- `hand_type` (`right` | `left`, default `right`) — selects the axis signs / mapping inside the DexHand SDK.
- `can_iface` (default `can0`) — the CAN interface the hand is wired to.
- `bring_can_up` (default `false`) — when true, init brings a DOWN interface up at `baudrate` (loading `can_driver` first if given). This needs root, `sudo -n`, or passwordless sudo rules for `ip link set … type can …` / `ip link set … up` / `modprobe <driver>`.
- `baudrate` (default `1000000`) — must match the hand controller firmware.
- `tactile_timeout_s` / `tactile_max_age_s` — freshness knobs for `get_tactile` (shared-lock wait and max data age; `ok` / `complete` / `fresh` are separate).

Every field also falls back to a matching `D1_HAND_*` env var.

## Dependencies and permissions

- An aarch64 host running Linux with Python 3.10, `uv` on `PATH`, and Robonix installed with this clone registered (`rbnx setup`). The SDK ships only as a cp310 aarch64 wheel, so the build stops with an error on any other host.
- The BeingBeyond D1 EDU SDK. `scripts/fetch_sdk.sh` downloads the SDK wheel (version 0.2.0, MIT license) and its dependency lock file from [BeingBeyond/Beingbeyond_D1_edu_nx](https://github.com/BeingBeyond/Beingbeyond_D1_edu_nx), pinned to commit `e6e75b6`, and verifies both by SHA-256. The download goes straight to GitHub and honours the usual `HTTPS_PROXY` environment variable. The files are cached under `~/.cache/robonix/assets` and reused by later builds.
- CAN permissions: see `bring_can_up` above; when not running as root, pre-configure the interface or install passwordless sudo rules.
- `scripts/build.sh` creates the environment from `python3.10`; set `D1_HAND_PYTHON` to another 3.10 interpreter.

`scripts/build.sh` creates the environment under `rbnx-build/venv` and installs the SDK's lock file, the SDK, `robonix-api` and `requirements.txt`; nothing needs to be installed by hand.

## Build and run

```bash
bash scripts/build.sh      # fetch the SDK, create rbnx-build/venv, install dependencies, generate bindings, compile and import check
bash scripts/start.sh      # needs a running Atlas; normally started by rbnx boot from a deployment manifest
rbnx caps -v | grep d1_edu # check the 7 capabilities and the provider is ACTIVE
```

`on_shutdown` stops hand output. There is no cleanup beyond that, so no `scripts/stop.sh` is provided.

## Safety

- Commands are validated before dispatch: non-finite values, values outside normalized `[0, 1]` or unknown axis names are **rejected without action** (never clamped or truncated).
- Do the read-only checks first (`info` / `get_state`) before commanding `move_joint`.
- For the first close, lower the ceiling with `set_joint_torque_limits` to avoid pinching a finger or damaging the hand.
- A sent command is not an arrived position, and tactile contact is not a grasp — check `ok` / `complete` / `fresh` separately before trusting a reading.

## Layout

```text
package_manifest.yaml   config.spec   requirements.txt
README.md   README_zh.md
scripts/{build.sh, start.sh, fetch_sdk.sh}
d1_hand/{__init__.py, main.py}
capabilities/{primitive/hand/*.toml, lib/hand/{srv/*.srv, msg/TactileMatrix.msg}}
```

## License

MulanPSL-2.0

# linker-l20-standalone

Robonix deployment for a **standalone LinkerHand L20** (LinkerBot LHT20, right hand, sixteen axes over classic CAN 1 Mbit/s) — no arm, no mobile base, no camera. The hand is driven through the shared monorepo primitive [`primitives/hand/linker_l20`](../../primitives/hand/linker_l20) serving all ten standard `robonix/primitive/hand/*` contracts.

This directory is the deployment assembly inside the Robonix monorepo: `robonix_manifest.yaml` lists every package to bring up with its runtime config, `soma.yaml` + `urdf/` are the body description served by `robonix-soma`, `config/assets.yaml` + `scripts/fetch_meshes.sh` fetch the STL meshes from Robonix Hub, and `.env.example` is the LLM credential template. The hand primitive lives in the shared monorepo package [`primitives/hand/linker_l20`](../../primitives/hand/linker_l20) and is referenced by `path:`.

## Demo

![LinkerHand L20 dexterous hand](./assets/robot.jpg)

Product image of the LinkerHand L20 hand (from the official `linker-bot/linkerhand-urdf` repository).

______________________________________________________________________

## 1. What it can do

| Capability                   | Tool / contract                                                       | Example request |
| ---------------------------- | --------------------------------------------------------------------- | --------------- |
| Per-axis position control    | `hand/info`, `hand/move_joint`                                        | (programmatic)  |
| Per-finger position control  | `hand/move_finger`                                                    | (programmatic)  |
| Per-axis / per-finger limits | `set_joint_{speed,torque}_limits`, `set_finger_{speed,torque}_limits` | (programmatic)  |
| Read measured state          | `hand/get_state`, `hand/state_joint`, `hand/state_finger`             | (programmatic)  |
| Show a safe static gesture   | `robonix/skill/finger_gesture/show_gesture` (MCP)                     | `peace`         |
| Count 1–5 finger test        | `robonix/skill/finger_gesture/count_to_five` (MCP)                    | `hold_s=1`      |
| Finger-dance showcase        | `robonix/skill/finger_gesture/finger_dance` (MCP)                     | `duration_s=5`  |

It cannot reach, lift, move or see anything: there is no arm, no mobile base and no camera in this deployment. `soma.yaml`'s `cannot_do` states this explicitly so pilot does not attempt object manipulation.

The deployment ships one layout-agnostic skill, `finger_gesture`, which reads the `(finger, type)` layout from `hand/info` and drives `hand/move_finger` (see section 6). The generic six-axis hand skills (`hand_gesture`, `hand_pose`) reject or mis-map this sixteen-axis hand and are not enabled.

______________________________________________________________________

## 2. Package roster

Manifest order is boot order. The names below match `- name:` in `robonix_manifest.yaml`, which is also what `rbnx caps` displays.

| Section     | Name             | Source                                                               |
| ----------- | ---------------- | -------------------------------------------------------------------- |
| `primitive` | `l20_hand`       | [`primitives/hand/linker_l20`](../../primitives/hand/linker_l20)     |
| `skill`     | `finger_gesture` | [`./skills/finger_gesture`](./skills/finger_gesture) (package-local) |

The primitive owns the SocketCAN interface (`can0`, 1 Mbit/s) and serves all ten `robonix/primitive/hand/*` contracts (info, get_state, move_finger, move_joint, per-axis / per-finger speed & torque limits, state_joint / state_finger streams). It uses the official MIT-licensed `linkerbot-hand` PyPI SDK; the package build fetches it via `uv`, so no vendored driver code lives in the tree.

______________________________________________________________________

## 3. Deployment facts

| Item              | Value                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                   |
| ----------------- | --------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Compute platform  | Linux `x86_64`, native (no Docker/ROS 2 required); built from the Robonix monorepo and validated with `rbnx` on the physical hand                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                       |
| Hardware          | LinkerHand L20 (LinkerBot LHT20, right hand) five-finger dexterous hand, sixteen actuated axes, five mechanically coupled DIP joints; USB-CAN adapter on SocketCAN `can0` at 1 Mbit/s via the `linkerbot-hand` SDK. No arm, base, camera, lidar or IMU. No tactile sensing.                                                                                                                                                                                                                                                                                                                                                             |
| Coordinate frames | Root `hand_base_link` from `urdf/linkerhand_l20_right.urdf`; thumb chain `thumb_rotation→thumb_roll→thumb_root→thumb_tip→thumb_dip`, each finger `{index,middle,ring,pinky}_abd→*_root→*_tip→*_dip`. No `base_link`/`odom` (bench-mounted hand). Single frame source: Soma `get_urdf` → client Vitals (no ROS 2 TF)                                                                                                                                                                                                                                                                                                                     |
| Safety boundary   | CAN access needs `can0` up + permissions (`sudo ip link set can0 up type can bitrate 1000000` or `PREFLIGHT_SUDO_PASS`); per-axis normalized `[0,1]` contract validation (no clamping); polarity calibrated in `primitives/hand/linker_l20` (`protocol.INVERTED_AXES`); deployment starts with conservative speed ceiling `0.2` and torque ceiling `0.3` on all 16 axes; `on_init`/`on_shutdown` never send position commands; no autonomous motion or watchdog commands (the hand keeps its last target); the hand has no hardware e-stop input — cut power/unplug to stop it; first real-hand motion test needs operator confirmation |

______________________________________________________________________

## 4. Prerequisites

- **Robonix tooling** built and set up from the repository root: `make install`, `rbnx setup <repo>`.

- **Robonix checkout root**: every command below runs from the repository root with `export ROBONIX_SOURCE_PATH="$(pwd -P)"` and the manifest at `robots/linker-l20-standalone/robonix_manifest.yaml`.

- **LLM upstream**: copy `robots/linker-l20-standalone/.env.example` to `.env` and fill `VLM_API_KEY` / `VLM_BASE_URL` / `VLM_MODEL` (text planner only; no camera).

- **CAN interface**: USB-CAN adapter plugged in as SocketCAN `can0`; bring it up at 1 Mbit/s before boot:

  ```bash
  sudo ip link set can0 up type can bitrate 1000000
  ```

  Alternatively export `PREFLIGHT_SUDO_PASS` so the primitive's init can attempt bring-up itself.

- **Physical safety**: the hand's base is bench-mounted; clear the finger sweep area before any motion. Have a way to cut power within reach.

______________________________________________________________________

## 5. Install, build, and run

### 5.1 Fetch the STL meshes (optional for build, needed for URDF geometry)

```bash
bash robots/linker-l20-standalone/scripts/fetch_meshes.sh
```

The mesh archive `linker-l20-standalone-meshes-v1.zip` is published as the Robonix Hub asset `linker-l20-standalone-meshes` (`kind: robot_mesh`, `version: v1`, `robot: linker-l20-standalone`, `license: Apache-2.0`). Its zip root holds `asset_manifest.yaml` and the 22 STL files under `urdf/meshes/`. `config/assets.yaml` holds the public Hub download `url` and `sha256`: the `sha256` is precomputed from the generated upload archive (`409b64cc…f2bb`) and the `url` points at the approved Hub asset. The script caches the zip under `${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}/<sha256>.zip`, verifies its SHA-256, rejects unsafe archive paths, and unpacks idempotently into `urdf/meshes/` (gitignored). Missing meshes do not block URDF parsing or `rbnx build`.

To publish or update the asset:

1. Package the meshes with `asset_manifest.yaml` at the zip root (`kind: robot_mesh`, `asset_id: linker-l20-standalone-meshes`, `robot: linker-l20-standalone`, `version: v1`, `license: Apache-2.0`, `description: "LinkerHand L20 right-hand STL meshes for robots/linker-l20-standalone"`) and `urdf/meshes/*.STL` under it.
2. Sign in at <https://hub.robonix.cn> (GitHub login, or generate a personal API Key for the curl upload), open "Upload asset", and fill: asset type `robot_mesh` (robot mesh), asset ID `linker-l20-standalone-meshes`, version `v1`, robot `linker-l20-standalone`, license `Apache-2.0`, file `linker-l20-standalone-meshes-v1.zip`. Approved versions are immutable: bump the version (e.g. `v2`) for updates.
3. After approval, copy the public download link and SHA-256 into `config/assets.yaml`. The public URL rule is `https://hub.robonix.cn/download/robot-assets/<kind>/<asset_id>/<version>/<filename>`, e.g. `https://hub.robonix.cn/download/robot-assets/robot_mesh/linker-l20-standalone-meshes/v1/linker-l20-standalone-meshes-v1.zip`.
4. Run `bash robots/linker-l20-standalone/scripts/fetch_meshes.sh`.

### 5.2 Build the primitive and the deployment

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"

# Build the hand primitive (uv venv + rbnx codegen --mcp + linkerbot-hand SDK)
bash primitives/hand/linker_l20/scripts/build.sh

# Build all packages referenced by the deployment manifest (primitive + skill)
rbnx build -f robots/linker-l20-standalone/robonix_manifest.yaml

# No-hardware unit tests
bash primitives/hand/linker_l20/scripts/test.sh
bash robots/linker-l20-standalone/skills/finger_gesture/scripts/test.sh
```

### 5.3 No-motion acceptance check (no hardware needed)

```bash
rbnx build -f robots/linker-l20-standalone/deploy/no-motion/robonix_manifest.yaml
rbnx boot -v -f robots/linker-l20-standalone/deploy/no-motion/robonix_manifest.yaml
rbnx caps -v
rbnx inspect
rbnx shutdown -f robots/linker-l20-standalone/deploy/no-motion/robonix_manifest.yaml
```

The no-motion manifest boots Atlas / Soma (with `../../soma.yaml` and its URDF) / Vitals / Chronos / Executor / Pilot and no primitive, so it never opens CAN and never moves the hand.

### 5.4 Boot with the real hand (motion possible)

```bash
rbnx boot -v -f robots/linker-l20-standalone/robonix_manifest.yaml
rbnx caps -v
```

`on_init` of `l20_hand` only opens the SDK session, reads the current positions once, and applies the configured speed/torque ceilings — it sends no position command. Motion only happens when an operator or program calls `move_joint` / `move_finger`, or when the `finger_gesture` skill is activated and one of its MCP tools (`show_gesture` / `count_to_five` / `finger_dance`) is called. The first real-hand motion test needs operator confirmation (clear the sweep area; keep power cutoff within reach).

### 5.5 Shutdown

```bash
rbnx shutdown -f robots/linker-l20-standalone/robonix_manifest.yaml
```

`on_shutdown` stops the state poller and closes the SDK session without sending a position command; the hand holds its last target.

______________________________________________________________________

## 6. Skills

Enabled skill: `finger_gesture` (`robonix/skill/finger_gesture/show_gesture`, `robonix/skill/finger_gesture/count_to_five` and `robonix/skill/finger_gesture/finger_dance`, MCP), shipped package-local at [`skills/finger_gesture`](./skills/finger_gesture).

Why not the generic six-axis hand skills:

- `syswonder/skill-hand-gesture-rbnx` rejects any hand whose `hand/info` does not report exactly 6 axes;
- `syswonder/skill-hand-pose-rbnx` maps six named canonical roles (`thumb_bend`, `thumb_rotate`, `index`, `middle`, `ring`, `pinky`) onto reported axis names and raises on duplicate roles — the L20 reports `thumb_roll`/`thumb_root`/`thumb_tip` and `*_abd`/`*_root`/`*_tip`.

`finger_gesture` follows the same idea as `hand_pose` (safe static gestures: `open`, `fist`, `point`, `peace`, `three`, `four`, `thumbs_up`, `six`, `claw`, `relaxed`, plus aliases including `five` = `open`; `hold_s` default 2 s, capped at 10 s) but addresses no axis names: it discovers `hand/info` and `hand/move_finger` through atlas, validates that `hand/info` reports the contract-standard `(finger, type)` groups `(thumb, oppose)`, `(thumb, bend)` and `(index|middle|ring|pinky, bend)` (optional `sway`/`other` groups are left untouched by static gestures), and sends one `move_finger` RPC per pose and one to reopen. Any hand with that layout can run it unchanged.

The `count_to_five` hardware test tool shows `point` (1), `peace` (2), `three` (3), `four` (4), then `open` (5), running `open_hand()` immediately after each number so the hand resets before the next number starts; `hold_s` is per number (default 2 s).

The `finger_dance` capability-showcase tool sends a conservative phased finger-wave frame every 0.1 s for `duration_s` (default 3 s, capped at 30 s): finger bends 0..0.8 with per-finger phase offsets, thumb bend/opposition 0..0.3, and — when `hand/info` reports them — finger sway 0.38..0.62 around neutral 0.5 plus thumb roll 0.4..0.6 around its mid-travel 0.5 (the contract defines its 0/1 as the two end stops). On the L20 those eleven `(finger, type)` groups cover all sixteen actuator axes; on a standard six-axis hand it uses only the required bend/oppose groups. It restores the neutral rest pose on completion, error, cancellation or deactivation; static gestures leave optional groups untouched.

Safety: `rbnx boot` leaves the skill INACTIVE; the executor activates it on the first MCP call. Every `show_gesture` / `count_to_five` / `finger_dance` call moves the real hand — confirm with the operator first and clear the finger sweep area. A primitive rejection or RPC failure is returned as `ok=false` and the hand is reopened in a `finally` block; `on_deactivate` interrupts an in-flight call and reopens the hand, and `on_shutdown` interrupts the wait and only closes channels (no motion).

______________________________________________________________________

## 7. Directory layout

```text
robots/linker-l20-standalone/
├── robonix_manifest.yaml          # deployment: system services + l20_hand primitive
├── soma.yaml                      # body model: URDF path, component tree, exports
├── urdf/
│   ├── README.md                  # URDF provenance, joint table, mesh asset notes
│   ├── linkerhand_l20_right.urdf  # 22 links, 21 joints (16 actuated + 5 mimic)
│   └── meshes/                    # fetched from Robonix Hub (gitignored)
├── skills/
│   └── finger_gesture/            # layout-agnostic gesture skill (MCP)
├── config/
│   └── assets.yaml                # Robonix Hub mesh asset url + sha256
├── scripts/
│   └── fetch_meshes.sh            # cached, verified, safe mesh fetcher
├── deploy/
│   └── no-motion/
│       └── robonix_manifest.yaml  # system services only, no hardware primitive
├── assets/
│   └── robot.jpg                  # catalog preview image (<= 512 KiB)
├── .env.example
├── .gitignore
├── THIRD_PARTY_NOTICES.md         # linker-bot/linkerhand-urdf Apache-2.0 notice
└── README.md
```

______________________________________________________________________

## 8. Licensing and attribution

Deployment files are MulanPSL-2.0. The URDF and STL meshes are adapted from `linker-bot/linkerhand-urdf` (Apache-2.0) — see [`THIRD_PARTY_NOTICES.md`](./THIRD_PARTY_NOTICES.md) and [`urdf/README.md`](./urdf/README.md). `assets/robot.jpg` is the official LinkerHand L20 product image from the same repository, included as a preview and not covered by MulanPSL-2.0.

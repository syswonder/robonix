# inspire-rh56-standalone

Robonix deployment for a **standalone Inspire Robots RH56DFX-2R** five-finger dexterous hand (right hand, six axes, USB serial Modbus RTU) — no arm, no mobile base, no camera. The hand performs a finger "dance" and static gestures on voice or text command through pilot.

This directory is the deployment assembly inside the Robonix monorepo: `robonix_manifest.yaml` lists every package to bring up with its runtime config, `soma.yaml` + `urdf/` are the body description served by `robonix-soma`, `config/assets.yaml` + `scripts/fetch_meshes.sh` fetch the STL meshes from Robonix Hub, and `.env.example` is the LLM credential template. The hand primitive lives in the shared monorepo package [`primitives/hand/inspire_rh56`](../../primitives/hand/inspire_rh56) and is referenced by `path:`. The generic `hand_gesture` and `hand_pose` skills remain independently maintained repositories fetched by `url:`.

The original standalone deployment repository is [`syswonder/robot-inspire-rh56`](https://github.com/syswonder/robot-inspire-rh56).

## Demo

![Inspire RH56DFX-2R dexterous hand](./assets/robot.jpg)

Product image of the Inspire RH56DFX-2R hand (official Inspire Robots RH56DFX series image). A short clip recorded on the physical RH56DFX-2R hand remains in the standalone repository: [assets/demo.mp4](https://github.com/syswonder/robot-inspire-rh56/blob/main/assets/demo.mp4) (3.3 s, H.264, no audio).

______________________________________________________________________

## 1. What it can do

| Capability                         | Tool                                       | Example request                               |
| ---------------------------------- | ------------------------------------------ | --------------------------------------------- |
| Finger dance                       | `gesture_dance`                            | "dance" / "wiggle your fingers for 5 seconds" |
| Static gestures                    | `show_gesture`                             | "peace" / "fist" / "point" / "open"           |
| Per-axis position / speed / torque | the hand primitive's contracts             | (programmatic)                                |
| Read measured state                | `get_state`, `state_joint`, `state_finger` | (programmatic)                                |

It cannot reach, lift, move or see anything: there is no arm and no camera in this deployment. `soma.yaml`'s `cannot_do` states this explicitly so pilot does not attempt object manipulation.

______________________________________________________________________

## 2. Package roster

Manifest order is boot order. The names below match `- name:` in `robonix_manifest.yaml`, which is also what `rbnx caps` displays.

| Section     | Name           | Source                                                                          |
| ----------- | -------------- | ------------------------------------------------------------------------------- |
| `primitive` | `inspire_hand` | [`primitives/hand/inspire_rh56`](../../primitives/hand/inspire_rh56)            |
| `skill`     | `hand_gesture` | [skill-hand-gesture-rbnx](https://github.com/syswonder/skill-hand-gesture-rbnx) |
| `skill`     | `hand_pose`    | [skill-hand-pose-rbnx](https://github.com/syswonder/skill-hand-pose-rbnx)       |

The primitive owns the USB serial port and serves all ten `robonix/primitive/hand/*` contracts (info, get_state, move_finger, move_joint, per-axis / per-finger speed & torque limits, state streams). The RH56 Modbus RTU backend is part of the package, so a build needs no vendor SDK download.

The skills are **standalone, generic packages** reused from `syswonder/skill-hand-gesture-rbnx` and `syswonder/skill-hand-pose-rbnx` (adapted to current package conventions: `transport: mcp`, self-contained uv build). Nothing in them is tied to a particular robot: each is a pure consumer that discovers the primitive through atlas and reads the axis order from `hand/info` at activation. `hand_gesture` exposes one MCP tool `robonix/skill/hand_gesture/gesture_dance` (`duration_s`, default 3 s, max 30 s), drives a 6-axis dance vector, stays `INACTIVE` after boot, and is activated just-in-time on its first MCP call.

`hand_pose` exposes one MCP tool `robonix/skill/hand_pose/show_gesture` with nine conservative static poses (`open`, `fist`, `point`, `peace`, `three`, `thumbs_up`, `six`, `claw`, `relaxed`); each pose is held for `hold_s` (default 2 s, max 10 s) and the hand always returns to open.

______________________________________________________________________

## 3. Deployment facts

| Item              | Value                                                                                                                                                                                                                                                                                                                                                                                                                                                                                                    |
| ----------------- | -------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- |
| Compute platform  | Linux `x86_64`, native (no Docker/ROS 2 required); built from the Robonix monorepo and validated with `rbnx 1.1.0` (71b85571) on the physical hand                                                                                                                                                                                                                                                                                                                                                       |
| Hardware          | Inspire Robots RH56DFX-2R (right hand, no wrist, non-tactile) five-finger hand, six axes; CH340 USB serial `/dev/ttyUSB0`, Modbus RTU 115200 8N1, slave 1. No arm, base, camera, lidar or IMU                                                                                                                                                                                                                                                                                                            |
| Coordinate frames | Root `hand_base_link` from `urdf/inspire_rh56_right.urdf`; trees `thumb_base_link→thumb_link→thumb_3→thumb_4`, `{index,middle,ring,pinky}_link→*_2`, plus `palm_link` and fixed pad/fingertip links. No `base_link`/`odom` (bench-mounted hand). Single frame source: Soma `get_urdf` → client Vitals (no ROS 2 TF)                                                                                                                                                                                      |
| Safety boundary   | Serial access requires `dialout`/ACL; per-axis normalized `[0,1]` contract validation (no clamping), raw travel calibrated via `axis_angle_ranges`; force ceiling `init_force_g=200` g, `max_force_g=1000` g, `max_speed_raw=1000`; `on_init`/`on_shutdown` never write `ANGLE_SET`; no autonomous motion or watchdog commands (the hand stays at its last commanded pose); the hand has no hardware e-stop input — cut power/unplug to stop it; first real-hand motion test needs operator confirmation |

______________________________________________________________________

## 4. Prerequisites

- **Hardware**: an Inspire RH56 hand on a CH340 USB-serial adapter, plugged in as `/dev/ttyUSB0` and writable by the current user (`dialout` group or an ACL): `ls -l /dev/ttyUSB0`. If not, add the user to `dialout` or run `sudo setfacl -m u:$USER:rw /dev/ttyUSB0`.
- **`robonix-cli`** (`rbnx`, validated with 1.1.0) on `PATH`, with this Robonix source tree registered (`rbnx setup`).
- **`uv`** on `PATH` for the package venvs (deps installed from the TUNA mirror by default; override `UV_INDEX_URL` if needed).
- **An LLM endpoint** for pilot. Copy `.env.example` → `.env`, fill `VLM_BASE_URL` / `VLM_API_KEY` / `VLM_MODEL`, and export them into the shell that runs `rbnx` (`set -a; source .env; set +a`). No image input is needed — this deployment has no camera, so the model is only a text planner.
- **Robonix source root**: run commands from the repository root and export `ROBONIX_SOURCE_PATH="$(pwd -P)"` so the manifest's `path: ${ROBONIX_SOURCE_PATH}/primitives/hand/inspire_rh56` resolves.
- **URDF meshes (optional for build)**: the 70 STL meshes are externalized to Robonix Hub, not committed here. Fetch them into `urdf/meshes/` with `bash robots/inspire-rh56-standalone/scripts/fetch_meshes.sh` (see [urdf/README.md](./urdf/README.md)); missing meshes do not block URDF parsing.

______________________________________________________________________

## 5. Configuration — what to check before running

### 5.1 Serial device and permissions

The RH56 runs fixed **115200 8N1, Modbus RTU, slave address 1** on the CH340 device. Shut down any other controller on the serial port first — a vendor GUI or another driver holding `/dev/ttyUSB0` makes init fail. The primitive raises no privileges.

### 5.2 Manifest knobs

Everything tunable is in `robonix_manifest.yaml` under the `inspire_hand` `config:` block (see also [`primitives/hand/inspire_rh56/config.spec`](../../primitives/hand/inspire_rh56/config.spec)):

- `port` — serial device, default `/dev/ttyUSB0`.
- `baudrate` / `slave_id` — default `115200` / `1` (RH56 fixed).
- `publish_rate_hz` — state stream poll rate, default `10.0`.
- `init_force_g` — conservative `FORCE_SET` ceiling (g) applied at init for collision protection, default `200` (`null` leaves the hand's current value).
- `max_force_g` / `max_speed_raw` — raw ceilings for normalized torque / speed limits (`1.0 → ceiling`).
- `read_timeout_s` — serial read window, default `0.5`.
- `axis_angle_ranges` — per-axis raw travel endpoints, default bend axes `[1000, 0]`, `thumb_rotate` `[0, 1000]`.

Both skills take no config (`config: {}`) — the dance duration and pose hold time are per-call arguments.

### 5.3 Per-body limits

Every physical body (left vs right hand, RH56 variant, any unit whose thumb rotation direction or travel differs) is calibrated through primitive config, not code changes:

- `axis_angle_ranges`: per-axis raw `ANGLE_SET` endpoints `[raw_at_0, raw_at_1]` (0..1000) — shrink travel to set soft mechanical limits, flip polarity, or match a unit's calibration. `thumb_rotate` direction must be confirmed on the physical unit.
- `max_force_g` / `max_speed_raw`: raw ceilings for normalized torque / speed limits.
- `init_force_g`: conservative `FORCE_SET` ceiling applied at init.

Keep `urdf/inspire_rh56_right.urdf` limits, `soma.yaml` components and the primitive's `axis_angle_ranges` consistent for each body.

______________________________________________________________________

## 6. Build and run

### 6.1 Per-session bring-up

From the Robonix repository root:

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
rbnx build -f robots/inspire-rh56-standalone/robonix_manifest.yaml   # build primitive + skills (venv, deps, codegen)
rbnx boot  -f robots/inspire-rh56-standalone/robonix_manifest.yaml   # bring up the stack, until Ctrl-C
```

Then, in another shell (export `ROBONIX_SOURCE_PATH` there too):

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
rbnx caps -v                # every capability and its provider state
rbnx validate primitives/hand/inspire_rh56
rbnx inspect
rbnx logs -t inspire_hand
rbnx shutdown -f robots/inspire-rh56-standalone/robonix_manifest.yaml
```

`rbnx build` summary must show `Failed: 0`, `Skipped: 0`, `Built == Total`.

### 6.2 No-motion acceptance

[`deploy/no-motion/robonix_manifest.yaml`](./deploy/no-motion/robonix_manifest.yaml) is the same system without the `inspire_hand` primitive — it boots without opening the serial port or touching the hand:

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
rbnx boot -v -f robots/inspire-rh56-standalone/deploy/no-motion/robonix_manifest.yaml
rbnx caps -v
rbnx inspect
rbnx shutdown -f robots/inspire-rh56-standalone/deploy/no-motion/robonix_manifest.yaml
```

### 6.3 Full deployment

`rbnx boot -v -f robots/inspire-rh56-standalone/robonix_manifest.yaml` touches the serial port: init reads registers and applies the 200 g `FORCE_SET` ceiling, but does **not** write `ANGLE_SET` and does not move the hand.

Do **not** issue `move_joint` / `move_finger` / `set_*_limits` or invoke the generic hand skills against the physical hand until the operator has confirmed the motion test and the calibrated limits for this body.

### 6.4 After changing a package

Changes under `primitives/hand/inspire_rh56/` take effect on the next `rbnx build -f robots/inspire-rh56-standalone/robonix_manifest.yaml`. `url:` skill packages are cloned into `rbnx-boot/cache/<repo-name>/`. After changing a skill's `branch:`/tag or its published contents, force a re-clone and clean rebuild (stop the stack first — `rbnx clean -f` also clears runtime state):

```bash
rbnx clean -f robots/inspire-rh56-standalone/robonix_manifest.yaml --cache
rbnx build -f robots/inspire-rh56-standalone/robonix_manifest.yaml
```

______________________________________________________________________

## 7. Body model

`soma.yaml` describes a single body part — the hand — rooted at `hand_base_link`, with the six actuated axes and the ten contracts exported by the `inspire_hand` primitive instance. It is served verbatim to pilot as LLM body context.

`urdf/inspire_rh56_right.urdf` is a standalone right-hand mesh model adapted from [`ookkshirsagar/rh56dfx_description`](https://github.com/ookkshirsagar/rh56dfx_description) (MIT; meshes derived from Inspire Robotics CAD): 6 actuated joints with mechanically coupled `<mimic>` distal links (12 revolute total), renamed to the primitive/soma axis names, with the optional wrist removed. 35 links, 34 joints, 70 STL mesh references (~25 MB). The STL meshes are externalized to the Robonix Hub asset `inspire-rh56-standalone-meshes` (`kind: robot_mesh`, `version: v1`, `license: MIT`) and fetched with `scripts/fetch_meshes.sh`; `config/assets.yaml` holds the public download URL and SHA-256 once the asset is uploaded and approved. See [urdf/README.md](./urdf/README.md) for the joint tree, ranges and provenance.

No footprint is declared in `soma.yaml`: this is not a mobile body and there is no drivable base. The standalone `hand_base_link` is the only root of the coordinate tree.

______________________________________________________________________

## 8. Repository layout

```
robots/inspire-rh56-standalone/
├── robonix_manifest.yaml            # what to deploy, and with what config
├── deploy/
│   └── no-motion/
│       └── robonix_manifest.yaml    # same system without the hand primitive
├── soma.yaml                        # body model served to pilot
├── .env.example                     # LLM endpoint credential template
├── README.md                        # this file
├── THIRD_PARTY_NOTICES.md           # upstream MIT notice and provenance
├── .gitignore
├── config/
│   └── assets.yaml                  # Robonix Hub mesh asset URL + sha256
├── scripts/
│   └── fetch_meshes.sh              # fetch and unpack urdf/meshes/
├── urdf/
│   ├── inspire_rh56_right.urdf      # standalone right hand, root hand_base_link
│   ├── meshes/right/                # fetched visual/collision STL meshes (gitignored)
│   └── README.md                    # URDF provenance, joint tree, ranges
└── assets/
    └── robot.jpg                    # catalog preview image (<= 512 KiB)
```

The hand primitive lives at [`primitives/hand/inspire_rh56`](../../primitives/hand/inspire_rh56); `hand_gesture` and `hand_pose` stay in their own repositories and are fetched by `url:`. `rbnx-boot/`, `rbnx-build/`, `logs/`, `processes.json` and the fetched `urdf/meshes/` are git-ignored.

______________________________________________________________________

## 9. Units

Every hand value is normalized to **[0, 1]** per axis: position `0` = open / extended and `1` = closed / flexed (`thumb_rotate`: `0` = neutral, `1` = full opposition); speed and torque limits `0` = min and `1` = max. The RH56 firmware's raw `ANGLE_SET` (`0` = flexed, `1000` = open) — and per-body limits via `axis_angle_ranges` — are converted inside the primitive package. Force values in config (`init_force_g`, `max_force_g`) are in grams; the raw `FORCE_SET` registers take the same gram values.

______________________________________________________________________

## 10. Safety

- `on_init` never writes `ANGLE_SET`; the hand pose is not changed by boot.
- `on_shutdown` only stops polling and closes the serial port — it does not command any motion.
- `init_force_g=200` clamps all six axes' `FORCE_SET` to 200 g at init for collision protection (original value 500 g, `259` on thumb rotate). 100 g was tested first and stalled the pinky on large bends from fully open; 200 g was validated on all six axes, including a full 0..1 finger dance.
- Contract violations are rejected (`ok=false`, message), never clamped.
- The hand has no hardware e-stop input: cut power / unplug to stop it. Secure the hand before the first run; a dance moves all five fingers at once.
- Keep hands and objects clear of the fingers while the stack is running.
- Operator confirmation is required before reusing the skill or running motion tests on the real hand.

______________________________________________________________________

## 11. Troubleshooting

| Symptom                                                      | Likely cause                                                                                   | Fix                                                                                                                                     |
| ------------------------------------------------------------ | ---------------------------------------------------------------------------------------------- | --------------------------------------------------------------------------------------------------------------------------------------- |
| `/dev/ttyUSB0` missing or permission denied                  | Hand unplugged, wrong device, or user lacks dialout/ACL                                        | Check `ls -l /dev/ttyUSB0`; add user to `dialout` or `sudo setfacl -m u:$USER:rw /dev/ttyUSB0`                                          |
| Primitive init fails / no register response                  | Another process (vendor GUI, old stack, another driver) holds the serial port                  | Stop the other controller; confirm with `fuser /dev/ttyUSB0`                                                                            |
| Pinky stalls on large bends from fully open                  | `init_force_g` too low (100 g was tested and stalled)                                          | Keep `init_force_g: 200` (validated on all six axes) or raise cautiously                                                                |
| `hand_gesture` stays INACTIVE after boot                     | Expected — skill activates lazily on first MCP call                                            | Call the tool via pilot/client; no action needed                                                                                        |
| `unknown contract: robonix/skill/hand_gesture/gesture_dance` | Skill package not declared in the deployment manifest when atlas started                       | Keep `skill:` entry in `robonix_manifest.yaml` and restart the stack                                                                    |
| Hand model missing in client Vitals                          | Deployment `system.soma.robot_yaml` not pointing at `robots/inspire-rh56-standalone/soma.yaml` | Keep `system.soma.robot_yaml: ./soma.yaml` next to the manifest (or point it at `robots/inspire-rh56-standalone/soma.yaml`) and restart |
| Boot reports fewer components / port conflict                | Orphaned processes from an earlier stack                                                       | `rbnx shutdown -f robots/inspire-rh56-standalone/robonix_manifest.yaml`, check `ss -ltnp` for ports, then reboot                        |

______________________________________________________________________

## 12. Licensing and provenance

- Repository: **MulanPSL-2.0** (see the repository root [LICENSE](../../LICENSE)).
- Hand primitive in [`primitives/hand/inspire_rh56`](../../primitives/hand/inspire_rh56): **MulanPSL-2.0** (see the repository root `LICENSE`; original history in `syswonder/primitive-inspire-rh56-hand-rbnx`).
- Skills `hand_gesture` and `hand_pose`: **MulanPSL-2.0**, from `syswonder/skill-hand-gesture-rbnx` and `syswonder/skill-hand-pose-rbnx` (see their `LICENSE`).
- URDF and STL meshes: adapted from `ookkshirsagar/rh56dfx_description` (MIT; full notice in [THIRD_PARTY_NOTICES.md](./THIRD_PARTY_NOTICES.md)); the STL meshes remain subject to Inspire Robotics' terms of use and are hosted as the Robonix Hub asset `inspire-rh56-standalone-meshes`.
- `assets/robot.jpg`: official Inspire Robots RH56DFX series product image (first panel cropped from [RH56DFXbanner04.jpg](https://inspire-robots.com/tu/lqs/RH56DFX/RH56DFXbanner04.jpg)); copyright Inspire Robots, included as a product preview and not covered by MulanPSL-2.0. The demo clip recorded on our RH56DFX-2R unit remains in the standalone repository.

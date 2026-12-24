# linker-o6-standalone

*[Chinese](./README_zh.md)*

Robonix deployment for a **standalone LinkerHand O6** five-finger dexterous hand (six axes, CAN bus) — no arm, no mobile base, no camera. The hand performs a finger "dance" or static gestures on voice or text command through pilot.

This deployment lives in the main Robonix repository at `robots/linker-o6-standalone/` and is the **assembly**, holding no package source of its own. The `o6_hand` primitive comes from the main repo at `${ROBONIX_SOURCE_PATH}/primitives/hand/linker_o6`; the two skills are fetched by `url:` at build time into `rbnx-boot/cache/`. What lives here is:

- `robonix_manifest.yaml` — the deployment manifest listing every package to bring up, with its runtime config.
- `soma.yaml` + `urdf/linkerhand_o6_right.urdf` — the body description and URDF served by `robonix-soma` (see [urdf/README.md](./urdf/README.md)).
- `config/assets.yaml` + `scripts/fetch_meshes.sh` — the Robonix Hub asset pointer for the STL meshes and the fetcher that unpacks them into `urdf/meshes/`.
- `.env.example` — the LLM endpoint credential template (copy to `.env`).

<img src="./assets/robot.jpg" alt="LinkerHand O6 five-finger dexterous hand" width="560">

______________________________________________________________________

## 1. What it can do

| Capability                         | Tool                           | Example request                                               |
| ---------------------------------- | ------------------------------ | ------------------------------------------------------------- |
| Finger dance                       | `gesture_dance`                | "do a finger dance" / "wiggle your fingers for 5 seconds"     |
| Static hand gestures               | `show_gesture`                 | "show peace sign" / "make a fist" / "thumbs up for 3 seconds" |
| Per-axis position / speed / torque | the hand primitive's contracts | (programmatic)                                                |

It cannot reach, lift, move or see anything: there is no arm and no camera in this deployment. `soma.yaml`'s `cannot_do` states this explicitly so pilot does not attempt object manipulation.

______________________________________________________________________

## 2. Package roster

Manifest order is boot order. The names below match `- name:` in `robonix_manifest.yaml`, which is also what `rbnx caps` displays.

| Section     | Name           | Source                                                                                           |
| ----------- | -------------- | ------------------------------------------------------------------------------------------------ |
| `primitive` | `o6_hand`      | main repo `primitives/hand/linker_o6` (`path: ${ROBONIX_SOURCE_PATH}/primitives/hand/linker_o6`) |
| `skill`     | `hand_gesture` | [skill-hand-gesture-rbnx](https://github.com/syswonder/skill-hand-gesture-rbnx)                  |
| `skill`     | `hand_pose`    | [skill-hand-pose-rbnx](https://github.com/syswonder/skill-hand-pose-rbnx)                        |

The primitive owns the CAN bus and serves the five `robonix/primitive/hand/*` contracts (`info`, `move_joint`, `get_state`, `set_joint_speed_limits`, `set_joint_torque_limits`). It implements the LinkerHand O6 protocol directly over `python-can` / `pymodbus` without vendoring any vendor SDK.

Both skills are **standalone, generic packages**, reused verbatim rather than forked. Nothing in them is tied to a particular robot: both are pure consumers that discover the primitive through atlas and read axis names from `hand/info` at activation — `hand_gesture` drives a 6-axis rhythmic dance, and `hand_pose` shows nine conservative static poses (`open`, `fist`, `point`, `peace`, `three`, `thumbs_up`, `six`, `claw`, `relaxed`) before returning to open.

______________________________________________________________________

## 3. Prerequisites

- **Hardware**: a LinkerHand O6 hand and a USB-CAN adapter, wired and powered.
- **`robonix-cli`** (`rbnx`) on `PATH`, with the robonix source tree registered (`rbnx setup` in that tree). Run the commands below from that checkout with `export ROBONIX_SOURCE_PATH="$(pwd -P)"`, so `o6_hand`'s `${ROBONIX_SOURCE_PATH}/primitives/hand/linker_o6` path resolves.
- **`uv` / Python env**: each package's `scripts/build.sh` creates a self-contained `rbnx-build/venv` with its runtime dependencies (`python-can`, `numpy`, `grpcio`, `mcp`, `fastmcp`); override per package with `LINKERHAND_O6_PYTHON` / `HAND_GESTURE_PYTHON` / `HAND_POSE_PYTHON`.
- **An LLM endpoint** for pilot. Copy `.env.example` → `.env` and fill `VLM_BASE_URL` / `VLM_API_KEY` / `VLM_MODEL`. No image input is needed — this deployment has no camera, so the model is only a text planner.

______________________________________________________________________

## 4. Configuration — what to check before running

### 4.1 CAN bus

Bring the bus up **before** booting, at 1 Mbps:

```bash
sudo ip link set can0 up type can bitrate 1000000
ip -br link show can0          # confirm it exists and is up
```

The primitive will raise the interface itself if it is down, but that needs elevated rights (`PREFLIGHT_SUDO_PASS`, see `.env.example`). Bringing it up beforehand is preferred: then nothing in the deployment needs privileges.

Shut down any other controller on the bus first — the LinkerHand ROS/ROS2 SDK, a mocap glove, the vendor GUI. Two writers on one CAN bus fight over the hand.

### 4.2 Manifest knobs

Everything tunable is in `robonix_manifest.yaml`:

- `transport` — `can` (default).
- `hand_type` — `right` (CAN id `0x27`) or `left` (`0x28`). A wrong value means the hand never answers and init fails on the state readback.
- `can_iface` / `baudrate` — default `can0` at 1 Mbps.

Neither skill takes config (`config: {}`) — dance duration (`duration_s`) and static pose name / hold time (`gesture`, `hold_s`) are per-call arguments.

### 4.3 STL meshes

The 12 STL meshes referenced by the URDF are hosted on Robonix Hub, not committed here. Fill `url` and `sha256` in `config/assets.yaml` (archive `linker-o6-standalone-meshes-v1.zip`, `asset_id=linker-o6-standalone-meshes`, `robot=linker-o6-standalone`, `version=v1`, `license=MulanPSL-2.0`), then fetch them into `urdf/meshes/`:

```bash
bash robots/linker-o6-standalone/scripts/fetch_meshes.sh
```

The script caches the zip by sha256 under `${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}/<sha256>.zip`. It is optional for `rbnx build`; run it when soma should serve the URDF with meshes.

______________________________________________________________________

## 5. Build and run

### 5.1 Per-session bring-up

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
rbnx build -f robots/linker-o6-standalone/robonix_manifest.yaml     # build packages + run codegen
rbnx boot  -f robots/linker-o6-standalone/robonix_manifest.yaml     # bring up the stack, until Ctrl-C
```

Then, in another shell:

```bash
rbnx caps -v                # every capability and its provider state
rbnx tools                  # the MCP tools pilot can call
rbnx chat                   # talk to the robot
```

`rbnx shutdown` tears down a stack brought up by `rbnx boot`.

### 5.2 After changing a package

After changing code in one of the skill repos, drop the cached checkout or the old copy keeps booting:

```bash
rbnx clean -f robots/linker-o6-standalone/robonix_manifest.yaml --cache
rbnx build -f robots/linker-o6-standalone/robonix_manifest.yaml
```

______________________________________________________________________

## 6. Body model

`soma.yaml` describes a single body part — the hand — rooted at `hand_base_link`, with the six actuated axes and the contracts serving them. It is served verbatim to pilot as LLM body context.

`urdf/linkerhand_o6_right.urdf` is a standalone right-hand model: the arm, head and base links of the whole-body URDF it came from were dropped and `hand_base_link` promoted to the root. Joint names match the axis names the primitive reports through `hand/info`. The distal joints are `mimic` — six actuators, with each distal link following its proximal one mechanically. The vendor ships no O6 URDF in either its Python or ROS2 SDK, which is why this is derived rather than imported.

The footprint in `soma.yaml` is the hand base's own static hull, not a drivable base; soma validates that a footprint encloses the origin, and this deployment has no chassis.

______________________________________________________________________

## 7. Repository layout

```
robots/linker-o6-standalone/
├── robonix_manifest.yaml   # what to deploy, and with what config
├── soma.yaml               # body model served to pilot
├── .env.example            # LLM endpoint + optional sudo password for CAN
├── assets/robot.jpg        # catalog preview image
├── config/assets.yaml      # Robonix Hub pointer for the STL mesh archive
├── scripts/fetch_meshes.sh # download + verify + unpack urdf/meshes/
└── urdf/
    ├── README.md                  # URDF provenance, joint tree, frame conventions
    ├── linkerhand_o6_right.urdf   # standalone right hand, root link = hand_base_link
    └── meshes/right_hand/*.STL    # fetched, not committed (git-ignored)
```

`rbnx-boot/` (fetched packages and runtime logs) and `urdf/meshes/` are git-ignored.

______________________________________________________________________

## 8. Units

Every hand value is normalized to **[0, 1]** per axis: position `0` = open and `1` = closed; speed and torque limits `0` = min and `1` = max. The O6 firmware's raw 0–255 units — and the inverted polarity of its position values — are converted inside the primitive package.

______________________________________________________________________

## 9. Safety

- Secure the hand before the first run; a dance or static gesture moves the fingers at once.
- Lower the ceiling with `set_joint_torque_limits` before the first open/close to avoid pinching a finger or damaging a knuckle.
- The hand is commanded fully open at the end of every dance or static gesture, on any error, and on shutdown — it is never left mid-clench.
- Keep hands and objects clear of the fingers while the stack is running.

______________________________________________________________________

## 10. Troubleshooting

| Symptom                                                  | Likely cause                                                      | Fix                                                                   |
| -------------------------------------------------------- | ----------------------------------------------------------------- | --------------------------------------------------------------------- |
| Init fails on the state readback; the hand never answers | Wrong `hand_type` — right is CAN id `0x27`, left `0x28`           | Fix `hand_type` in `robonix_manifest.yaml` (§4.2)                     |
| The primitive won't start, reporting a missing interface | `can0` is down                                                    | Run the `ip link set` from §4.1; confirm with `ip -br link show can0` |
| Twitchy motion, or commands landing intermittently       | Another writer on the bus (ROS/ROS2 SDK, mocap glove, vendor GUI) | Shut the other controllers down — one writer per CAN bus              |
| Package code changed but behaviour didn't                | The old checkout in `rbnx-boot/cache/` is what booted             | Run the `rbnx clean --cache` from §5.2, then build                    |
| Pilot tries to grasp or carry something                  | `soma.yaml`'s `cannot_do` was edited or isn't taking effect       | There is no arm and no camera here; confirm `cannot_do` is intact     |

For deeper digging, every package leaves stdout/stderr in `rbnx-boot/logs/<name>.log`.

______________________________________________________________________

## 11. Reference

- Joint tree and frame conventions: [urdf/README.md](./urdf/README.md)
- Hand primitive: main repo `primitives/hand/linker_o6`
- Gesture dance skill: <https://github.com/syswonder/skill-hand-gesture-rbnx>
- Static gesture skill: <https://github.com/syswonder/skill-hand-pose-rbnx>
- robonix framework: <https://github.com/syswonder/robonix>

Each package's own README covers its contracts and failure modes in detail. When a package misbehaves, start there.

______________________________________________________________________

## 12. License

MulanPSL-2.0

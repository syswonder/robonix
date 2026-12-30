# Piper + LinkerHand O6 MuJoCo simulation body for Robonix

![Piper and LinkerHand O6 MuJoCo workbench deployment](assets/robot.jpg)

Integrates `piper_linker_sim/` (AgileX Piper 6-axis arm + LinkerHand O6 right dexterous hand) into Robonix, following the [Robonix "Onboarding a MuJoCo simulation body" guide](https://book.robonix.ai/integration-guide/mujoco-simulation-onboarding).

The scene is a **workbench pick-and-place cell**: three task objects sit on the table (red cube / green box / blue cylinder) together with three place-zone markers (left / center / right), and two cameras observe the workspace. Through `rbnx chat` you can ask "What skills do you have?" or "What is on the table?", and say "Pick up the red cube" or "Put it on the right".

**Two-layer architecture** (ROS 2 Humble and native MuJoCo; this repository follows the actual deployment docs):

```
Browser WebGL viewer <- HTTP live poses | piper_linker_sim (native, .venv Python, :8010)
                                       |  +-- manipulation.py  IK + pick/place state machine
                                       |  +-- /objects /camera/<n>/frame.jpg /manipulation/*
                                       | WebSocket client (bridge_client.py, 30 Hz state)
                                       v ws://127.0.0.1:8775
  robonix-ros-humble container (ROS 2 Humble, ROS_DOMAIN_ID=23)
  +-- bridge_node.py      sim/bridge_node.py -> /joint_states /arm/end_pose /clock
  |                                             /arm/joint_command /arm/pos_command /sim/reset
  |                                             /sim/task_objects
                                       ^
  rbnx boot: skill piper_linker + primitive piper_linker_arm
             + shared primitive robot_description -> /tf
               (publishes the Soma-owned URDF ../../urdf/roboarm.urdf; started by rbnx boot,
                not by this deployment)
```

The deployment itself starts no `robot_state_publisher`: the canonical combined URDF is owned by the robot description package at `../../urdf/roboarm.urdf` and is published as the TF tree by the shared `primitives/description/robot_description` primitive, which `rbnx boot` starts from the manifest.

## Capabilities users can invoke

| What you say                                                                | Capability invoked                                                    | Type      |
| --------------------------------------------------------------------------- | --------------------------------------------------------------------- | --------- |
| What skills do you have / what can you do                                   | `robonix/skill/manipulation/list_skills`                              | sync      |
| What is on the table                                                        | `robonix/skill/manipulation/scene_query`                              | sync      |
| Pick up the red cube                                                        | `robonix/skill/manipulation/pick_object`                              | **async** |
| Put it on the right                                                         | `robonix/skill/manipulation/place_object`                             | **async** |
| Make a fist / reach forward / set joint2 to 2 radians / query state / reset | `hand_gesture` / `arm_pose` / `set_joint` / `sim_state` / `sim_reset` | sync      |

`pick_object` and `place_object` each register `<id>/status` and `<id>/cancel`, which is how the Executor classifies them as asynchronous capabilities: a call returns `run_id` immediately, the whole motion runs in the background, and the status is polled every 2 s until a terminal state. The continuous-trajectory build of 2026-12-18 completed two rounds of text tasks in the real full stack in about 36.8 s and 31.1 s from sending to physical completion (including Pilot order intake and Python/JSON event reporting; timings are in `piper_linker_sim/README.md`). Actual wall-clock time depends on recording load and is not extrapolated to other machines.

For detailed capability descriptions, grasp implementation details and known boundaries, see [`skills/piper_linker/CAPABILITY.md`](skills/piper_linker/CAPABILITY.md).

## Directory structure

```
<deployment root>/                   # container mount point /workspace/mujoco
|-- robonix_manifest.yaml            # deployment manifest (system + primitives + skill)
|-- soma.yaml                        # body semantic description (arm + dexterous_hand + 9 capabilities)
|-- start.sh / stop.sh / build.sh
|-- .env.example                     # VLM configuration template
|-- .gitignore
|-- .python-version
|-- pyproject.toml / uv.lock         # simulator Python dependencies
|-- UPSTREAM.md                      # upstream commits, licenses, and Hub-hosted model assets
|-- assets/
|   `-- robot.jpg                    # the single retained preview image
|-- LICENSES/                        # AgileX MIT / LinkerHand Apache-2.0
|-- sim/
|   `-- bridge_node.py               # WebSocket <-> ROS 2 bridge (trimmed reference package: arm only)
|-- ros/
|   `-- run_bridge.sh                # starts bridge_node in the container (no robot_state_publisher)
|-- primitives/
|   |-- arm/                         # piper_linker_arm primitive (ROS topic capabilities)
|   `-- common/                      # shared provider modules from the reference package
|-- scripts/                         # primitive orchestration and pinned Hub asset fetcher
|-- tests/                           # deterministic integration scenarios (Robonix fake VLM driven, see tests/README.md)
|-- skills/
|   `-- piper_linker/                # simulation body skill (MCP <-> simulator HTTP API)
|       |-- capabilities/*.toml      # 14 contract declarations
|       |-- capabilities/lib/...     # srv IDL
|       `-- piper_linker/main.py
`-- piper_linker_sim/                # MuJoCo simulation body (scene + robot models + HTTP API)
    |-- scene.xml                    # table + 3 task objects + 3 place zones + 2 cameras
    |-- piper/                       # Piper MJCF (the 86 mesh files are provisioned from Hub at build time)
    |-- linkerhand_o6_right/         # O6 right-hand MJCF (the 12 STL meshes are provisioned from Hub)
    |-- model_assets.py              # resolves the assembled model root for the server and tools
    |-- server.py                    # HTTP API + bridge client + rendering
    |-- web_viewer.py / web/         # Three.js r180 WebGL live geometry front end (/legacy keeps old MJPEG)
    |-- manipulation.py              # pick/place state machine + async IK + C2 continuous joint trajectory
    |-- tools/                       # regression/calibration tools (pick_place_matrix etc.)
    |-- PROVENANCE.md                # per-file provenance and change list
    `-- README.md
```

The combined URDF is **not** stored inside this deployment: it lives at [`../../urdf/roboarm.urdf`](../../urdf/roboarm.urdf) (`robots/agilex-piper-o6/urdf/roboarm.urdf`), with its README at [`../../urdf/README.md`](../../urdf/README.md). `soma.yaml` points `urdf.path` at `../../urdf/roboarm.urdf`, and the shared `primitives/description/robot_description` primitive publishes it. The former local `urdf/` directory and its `make_urdf.py` generator were removed in migration; this deployment starts no separate `robot_state_publisher`.

> `reference/` (a copy of the syswonder reference package) and the upstream clones `agx_arm_sim/` and `linkerhand-urdf/` were kept only in the local working directory of the standalone source repository and were excluded by `.gitignore`; none of them are part of this migration. See [`UPSTREAM.md`](UPSTREAM.md).

## Runtime mesh assets (Robonix Hub)

The lightweight MJCF XML stays in git; the large rendering/collision meshes are **not committed**. The simulator needs them at runtime, so they are published as an immutable Robonix Hub `sim_scene` asset:

| Asset                          | Kind / version     | Contents                                                                          | Archive size | SHA-256                                                            |
| ------------------------------ | ------------------ | --------------------------------------------------------------------------------- | -----------: | ------------------------------------------------------------------ |
| `agilex-piper-o6-mujoco-scene` | `sim_scene` / `v1` | 86 Piper files (72 OBJ + 14 STL) and 12 O6 hand STL files: 45.90 MiB uncompressed |    12.70 MiB | `5b18926656589a6cca7ef5af8bcc2bce5ad88975e6675512b08cc47d1cb4e49d` |

Immutable download URL: <https://hub.robonix.cn/download/robot-assets/sim_scene/agilex-piper-o6-mujoco-scene/v1/agilex-piper-o6-mujoco-scene-v1.zip>.

`bash build.sh` first runs [`scripts/fetch-assets.sh`](scripts/fetch-assets.sh), and `start.sh` runs it again as an idempotent preparation step. The script:

1. downloads the pinned URL into `${ROBONIX_ASSETS_CACHE:-$HOME/.cache/robonix/assets}/<sha256>.zip` using a partial file and atomic rename;
2. verifies the archive's SHA-256 before caching or extraction and fails on any mismatch;
3. extracts locally to `rbnx-build/assets/mujoco/` and overlays the canonical tracked `scene.xml`, `piper/piper.xml` and `linkerhand_o6_right/linkerhand_o6_right.xml` from git;
4. reuses a verified cache archive without network access on later builds.

`piper_linker_sim/model_assets.py` points the server and development tools at that assembled tree (override with `PIPER_MUJOCO_MODEL_DIR`). The XML's `/xml` viewer still reads the canonical tracked XML. The optional URDF meshes are a separate `robot_mesh` asset described in [`../../urdf/README.md`](../../urdf/README.md); absence of mesh files does not affect URDF parsing, TF publication or joint control.

## Usage

Before the first run, the deployment root needs a local `.venv` holding the simulator's Python dependencies (`mujoco` etc.); `start.sh` launches the simulator with `.venv/bin/python`. The manifest resolves the shared packages `${ROBONIX_SOURCE_PATH}/primitives/description/robot_description` and `${ROBONIX_SOURCE_PATH}/services/client_gateway`, so `ROBONIX_SOURCE_PATH` must point at the Robonix source checkout when the manifest is expanded (it is normally derived by `rbnx setup`; export it yourself if it is unset). The `robonix-ros-humble` container must also be running (see "Known boundaries").

```bash
cd <deployment root>
uv sync                                # creates .venv from pyproject.toml / uv.lock
cp .env.example .env && vim .env      # fill in VLM_API_KEY
bash build.sh                          # fetch + verify Hub meshes, then rbnx build/codegen
bash start.sh                          # ensure Hub meshes -> container bridge -> simulation -> rbnx boot
# in another terminal
rbnx chat
```

Example `rbnx chat` commands:

- "What skills do you have"
- "What is on the table" / "How many things are on the table"
- "Pick up the red cube" / "Pick up the blue cylinder"
- "Put it on the right" / "Put it on the left" / "Put it in the center"
- "Open your hand" / "Make a fist" / "Make an OK sign" / "Thumbs up"
- "Reach the arm forward" / "Return to the home pose" / "Set joint2 to 2 radians"
- "Query the simulation state" / "Reset the simulation"

Simulation view: open `http://<host-ip>:8010` in a browser (WebGL live 3D); the legacy MJPEG interactive page is at `http://<host-ip>:8010/legacy`. The WebGL front end renders on a ~60 Hz cadence and reads low-latency float32 pose frames from `/web/state.bin`; the HUD shows the actual render fps and the state sync Hz separately (layout and measurements are in `piper_linker_sim/README.md`).

## Scene and cameras

The tabletop is **exactly at `z=0`**, in the same plane as the arm base (the arm sits on the table, not on the floor); its extent is `x in [-0.12, 0.78]`, `y in [-0.36, 0.36]`. Two rows sit on the tabletop:

- **3 task objects** in a row at `x=0.555`: `y=-0.255 / -0.075 / +0.105`, **spacing 18 cm**; size 5 x 5 x 9 cm (blue cylinder dia. 5 x 9 cm), mass 0.05-0.06 kg;
- **3 place zones** in a row at `x=0.40`: `y=+0.20 / 0.00 / -0.20`, **spacing 20 cm**; the markers are 6 x 6 cm purely visual geometry (`contype=0`) and take no part in physics.

The dimensions, spacing and positions were derived for this hand (in the flat-grasp pose the open thumb sweeps about 12 cm toward the palm side, and denser spacing knocks over neighbouring objects); the derivation is in [`piper_linker_sim/README.md`](piper_linker_sim/README.md).

| Camera      | Position                                                             | Purpose                                                       |
| ----------- | -------------------------------------------------------------------- | ------------------------------------------------------------- |
| `table_cam` | Above and in front-left of the tabletop, looking at the table centre | Overhead view of the workspace, all table objects at a glance |
| `front_cam` | Directly in front of the tabletop                                    | Front view                                                    |

```bash
curl -o /tmp/table.jpg http://127.0.0.1:8010/camera/table_cam/frame.jpg
curl http://127.0.0.1:8010/camera/table_cam/info   # intrinsics K + extrinsics
```

On the physical robot these two cameras correspond to `robonix/primitive/camera/{rgb,snapshot,intrinsics,extrinsics}`; this deployment does not yet connect a ROS camera primitive (see "Known boundaries").

## ROS 2 link verification (passed)

```bash
# list topics inside the container
docker exec robonix-ros-humble bash -c 'source /opt/ros/humble/setup.bash && \
  export ROS_DOMAIN_ID=23 && ros2 topic list'
# send a joint command (12 driven joints mapped by name; coupled joints follow automatically)
docker exec robonix-ros-humble bash -c 'source /opt/ros/humble/setup.bash && \
  export ROS_DOMAIN_ID=23 && ros2 topic pub --rate 20 /arm/joint_command \
  sensor_msgs/msg/JointState "{name: [joint2, rh_index_mcp_pitch], position: [2.4, 1.2]}"'
```

- `/joint_states`: 17 joints (6 arm + 11 hand) @30 Hz, simulation timestamps
- `/arm/joint_command` -> simulation actuators (verified: joint2 -> 2.4, index -> 1.2, DIP = 0.89 x MCP coupling)
- `/tf`: full tree `base_link -> ... -> rh_hand_base_link -> fingers`, published by the shared `robot_description` primitive from the canonical URDF; the deployment does not start its own `robot_state_publisher`.

## Joint mapping (ctrl array, 12 channels)

| Index | Channel                                  | Limit (rad)        |
| ----- | ---------------------------------------- | ------------------ |
| 0-5   | joint1..joint6 (arm)                     | see MJCF piper.xml |
| 6     | rh_thumb_cmc_yaw (thumb rotation)        | 0 - 1.36           |
| 7     | rh_thumb_cmc_pitch (thumb flexion)       | 0 - 0.58           |
| 8-11  | rh\_{index,middle,ring,pinky}\_mcp_pitch | 0 - 1.6            |

For the hand, 0 = open and the upper limit = maximum flexion; DIP/IP coupling is implemented by equality constraints inside the simulation (thumb 1.86x, four fingers 0.89x). qpos order (38): joint1-6, the 11 hand joints, then the freejoints of the 3 task objects (7 dimensions each).

## Robot description and meshes

The canonical combined URDF is [`../../urdf/roboarm.urdf`](../../urdf/roboarm.urdf), relative to this deployment root. It is self-contained model text: its relative `meshes/...` references only name optional rendering/collision geometry, which is hosted in the Hub `agilex-piper-o6-meshes` `robot_mesh` asset and fetched by [`../../urdf/scripts/fetch-assets.sh`](../../urdf/scripts/fetch-assets.sh) into `../../urdf/rbnx-build/assets/urdf/`. The meshes are not required for URDF parsing, TF or joint control.

`soma.yaml` sets `urdf.path: ../../urdf/roboarm.urdf`; Soma serves that URDF to the shared `primitives/description/robot_description` primitive, which runs `robot_state_publisher` to publish the TF tree. The deployment has no local `urdf/` copy, no `urdf/make_urdf.py` generator and no separate `robot_state_publisher` process. See [`../../urdf/README.md`](../../urdf/README.md) for the model package, its provenance and its licensing.

## End-to-end verification

Both paths were exercised successfully:

**Real VLM** (`rbnx ask`, the same gRPC path as `rbnx chat`):

| User phrase                   | Result                                                                                         |
| ----------------------------- | ---------------------------------------------------------------------------------------------- |
| What skills do you have       | OK - it read CAPABILITY.md by itself and returned 8 skills                                     |
| What is on the table          | OK - names/shapes/sizes/coordinates of the 3 objects                                           |
| Put the red cube on the right | OK - pick -> place -> **then used scene_query to re-check the placement**, reported completion |

> Ground-truth coordinates follow the current scene: the record above was produced on an earlier layout, so its coordinates are stale. The reproducible check is to run `tools/pick_place_matrix.py`, which compares the final placement directly against the place-zone centre (horizontal error; latest run below).

**Deterministic fake VLM**: the three scenarios under `tests/` (how to run them: [`tests/README.md`](tests/README.md)), used to remove the VLM layer and verify only the skill -> simulation path. There is also a full 3 objects x 3 place zones traversal: `tools/pick_place_matrix.py`. The early audit was 9/9 successful with placement errors of 1.1-2.1 cm; the 2026-12-18 continuous-trajectory build ran 2 repeats for each of 7 "object -> place zone" combinations in isolated simulation, 14/14 successful. Full re-test protocol, timings and smoothness data are collected in `piper_linker_sim/README.md`; do not mix numbers from different dates into one baseline.

## Known boundaries (next steps)

- **The VLM must choose correctly** (`VLM_*` in `.env`). Three pitfalls encountered, matched against the error:
  - `couldn't produce a valid robot plan after retrying once` + a reply from an unrelated persona -> the gateway routed the request to a backend with its own system prompt. Change the gateway or the model.
  - `VLM stream error: open VLM chat stream` -> transport-layer failure, not a protocol problem. First `curl` `${VLM_BASE_URL}/chat/completions` to check whether the endpoint is reachable.
  - **Do not set `max_tokens` for reasoning models**: `deepseek-flash` is a reasoning model; the token budget is consumed by reasoning first, `content` returns an empty string, and Pilot receives an empty reply. Robonix does not pass `max_tokens`, so using it directly is fine; a hand-written probe is where this bites.
- Configuration exercised in the original deployment: `VLM_BASE_URL=https://api.deepseek.com/v1` + `VLM_MODEL=deepseek-flash` (or `deepseek-chat`). Any OpenAI-compatible endpoint with tool and JSON support works.
- **One provider can have only one asynchronous capability**: the Executor classifies a capability as asynchronous by `<contract_id>/status` + `/cancel`, and MCP tool names take the last segment of the contract_id, so two asynchronous capabilities in the same skill would have identically named status tools. Here pick and place each register their own pair while sharing one implementation (task ids are global on the simulation side), so behaviour is identical; adding a third asynchronous capability requires splitting it into its own provider.
- **The build needs grpcio-tools**: `rbnx codegen` requires the `python3` on PATH to import `grpc_tools` when generating Python proto stubs. `build.sh` automatically looks for an interpreter that has it at `<deploy root>/.venv/bin/python3` (then `$HOME/miniconda3/bin/python3`) and other locations; if none is found it skips stub generation.
- **Cameras are HTTP only, not connected to a ROS camera primitive**: the simulation side has intrinsics, extrinsics and JPEG snapshots but publishes no `sensor_msgs/Image`. Connecting the Robonix `system/scene` semantic map service would require adding an image stream to the bridge and launching a scene container (heavy; needs GPU + YOLO/MobileSAM). Currently "what is on the table" is answered directly from simulation ground truth by the skill, which is more accurate than vision but does not go through the scene service.
- **Grasping is real finger friction clamping, with no suction or constraint fallback**: when the finger joint position servos close, the object blocks them; they stop part-way and build up normal force, lifting the object by friction. Physics solving and collision detection stay enabled throughout; an ungraspable object is a genuine failure. Thresholds (contact count, normal force, lift tracking) are in the "How grasping works" section of `skills/piper_linker/CAPABILITY.md`.
- **Container rebuild procedure**: the `robonix-ros:humble` image provides ROS 2 Humble. `ros/run_bridge.sh` installs the bridge's Python dependencies (`websockets>=13`, `grpcio`, `protobuf`, `fastmcp<4`) into the running container on first use and commits them back to the `robonix-ros:humble` image, so a rebuilt container gets them again by running the script. Recreate the container with:
  ```bash
  docker run -d --name robonix-ros-humble --net host --ipc host \
    --user "$(id -u):$(id -g)" -e HOME=/tmp \
    -v "$PWD:/workspace/mujoco" \
    -v "${ROBONIX_SOURCE_PATH:?export the Robonix checkout}/pylib:/robonix/pylib:ro" \
    robonix-ros:humble sleep infinity
  ```
  `--ipc host` shares Fast DDS's shared-memory transport with the host and peer containers. `--user` must match the host UID/GID so both sides can open each other's `/dev/shm` files, and `HOME=/tmp` gives ROS 2 a writable log directory when that UID is absent from the image's passwd file. The `robot_description` primitive uses the same options for its container.
  The pylib mount provides `robonix-api` to the container-side `piper_linker_arm` primitive. When no Docker container is available, `scripts/start-primitive.sh` falls back to running the primitive natively on the host ROS 2 Humble environment.
- A full clone of the third-party reference package failed once (GitHub network); its key files were kept in a local `reference/` directory of the standalone source repository, which is not part of this migration. See [`UPSTREAM.md`](UPSTREAM.md).

## License and provenance

- This project's own code is **MulanPSL-2.0**; the license text is the main repository's root [`LICENSE`](../../../../LICENSE). The standalone source repository's duplicate root `LICENSE` was intentionally not migrated.
- Third-party model data used by this deployment (AgileX Piper meshes and MJCF, LinkerHand O6 meshes): the rigid meshes are hosted as the Hub asset above, while license texts remain in [`LICENSES/`](LICENSES/); upstream commits, per-file byte-level verification results and the asset mapping are in [`UPSTREAM.md`](UPSTREAM.md); the per-file change list is in [`piper_linker_sim/PROVENANCE.md`](piper_linker_sim/PROVENANCE.md).
- The original source's demo recordings and re-test report (full-stack recordings, their final frame and the WebGL refresh-rate re-test report) stay in the standalone source repository and are not part of this migration. This deployment keeps only the single retained preview `assets/robot.jpg` shown at the top of this README.
- Robonix catalog identity: `robonix.robot.agilex.piper_linkerhand_mujoco` (declared in the `catalog:` block of `robonix_manifest.yaml`).

> WARNING: upstream `agx_arm_sim` only wrote "MIT License" in its README and has **no LICENSE file**; the copyright line in `LICENSES/AgileX-MIT.txt` is taken from AgileX's `piper_sdk` repository from the same vendor. For authoritative attribution, confirm with AgileX; see [`UPSTREAM.md`](UPSTREAM.md).

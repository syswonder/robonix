# Dobot Nova5

The [Nova5 deployment](robonix_manifest.yaml) uses a [Gemini 336L wrist camera](primitives/wrist_camera/README.md) to locate a box, a [Dobot Nova arm](../../primitives/arm/dobot_nova/README.md) to move it and a [DH PGI gripper](../../primitives/gripper/dh_pgi/README.md) to hold it. The [skill](skills/pick_return/README.md) records the pickup pose for placement and returns the arm home after release.

The manifest disables arm motion, PGI motion and jaw opening by default. Boot connects to the devices. Use [offline tests](#offline-tests) for development.

## Build inputs

Use Linux, Git, uv, Python 3.12 and the CLI and code generator from this Robonix checkout. The camera SDK needs a C compiler, Linux input headers and the OpenGL, GLib and libusb runtime libraries. See [SDK sources and licenses](THIRD_PARTY.md#runtime-dependencies).

## Build without hardware

Run these commands from the Robonix root with GitHub and PyPI access. The [shared build](../../primitives/_shared/README.md) fetches [nova5-support v0.3.0](https://github.com/mikequ95/nova5-support/releases/tag/v0.3.0) and verifies its Git tree. You can build all four packages without device settings or model credentials.

```bash
unset NOVA5_SUPPORT_SOURCE
git submodule update --init -- capabilities/lib/common_interfaces capabilities/lib/rcl_interfaces capabilities/lib/unique_identifier_msgs
rbnx setup
bash robots/dobot-nova5/setup.sh
python3 robots/dobot-nova5/scripts/fetch_meshes.py --check
```

Setup verifies the inputs and runs `rbnx build`. Each package generates bindings with its runtime Python and imports the driver without starting it. Building one primitive does not require the model.

When upgrading from `nova5-support` v0.2.0, rebuild all four packages with the commands above. Pick and place use the same [table-relative heights](skills/pick_return/README.md#grasp-heights) for planning and motion checks. Existing settings can omit `grasp` to keep the default heights. The home pose stays in `home_flange_mm_deg`.

## Meshes

The [URDF](model/nova5_base.urdf) ships with the deployment. Setup downloads the [v1 mesh bundle from Robonix Hub](https://hub.robonix.cn/download/robot-assets/robot_mesh/dobot-nova5-meshes/v1/dobot-nova5-meshes-v1.zip), which includes the 115 mm adapter. It checks the archive size, SHA-256 and individual file hashes against [assets.json](config/assets.json). See the [bundle manifest](config/asset_manifest.yaml) and [licenses and geometry](THIRD_PARTY.md#robot-model).

The download cache is `ROBONIX_ASSETS_CACHE` (default `~/.cache/robonix/assets`). To supply a prepared bundle offline, pass `--archive /path/to/dobot-nova5-meshes-v1.zip` to setup. The v1 ZIP has SHA-256 `22484cde38746ef73964f8eaac2f0b3b0e5bee036c478567df0be8a22096f288`. The installer verifies existing meshes and never overwrites them. Move an older or damaged `model/meshes` directory aside before reinstalling.

## Offline tests

Repeat the build with installed meshes or the verified download cache and cached Python dependencies.

```bash
set -eu
robot=robots/dobot-nova5
bash "$robot/setup.sh" --offline
python=rbnx-build/venv/bin/python
"$robot/skills/pick_return/$python" -B -m pytest -q -p no:cacheprovider "$robot/tests"
for pkg in primitives/arm/dobot_nova primitives/gripper/dh_pgi "$robot/primitives/wrist_camera" "$robot/skills/pick_return"; do
    (cd "$pkg" && "$python" -B -m pytest -q -p no:cacheprovider tests)
done
```

Run the deployment tests separately from the four package suites. Package discovery starts at each `package_manifest.yaml` and misses the parent deployment tests. Run all five suites after shared build, guard or calibration changes. Run the [support tests](../../primitives/_shared/README.md) in their own environment. The deployment suite checks provider bindings, motion permissions and geometry. Only a direct pytest run in a built environment can skip the binary geometry test when meshes are missing. Soma needs them for URDF attachments.

The skill tests use a faster clock for simulated motion. Set `NOVA5_TEST_REALTIME=1` before running them to check the same scenarios at normal speed. Both modes use simulated devices.

## Reusing one device

The [Dobot Nova arm](../../primitives/arm/dobot_nova/README.md#independent-use) and [PGI gripper](../../primitives/gripper/dh_pgi/README.md#independent-pgi) each build and run their own tests without this deployment or the other device. Independent installations can use the standard Python Channel with no task metadata. This deployment requires both sessions, the shared installation digest and the current task owner. Keep the four cooperating packages compatible when updating it.

## Installation files

Keep credentials, calibration data and task records outside the checkout. Fill in a private copy of [.env.example](.env.example) with the installation paths, dedicated PGI serial device and model endpoint credentials. Use shell quoting for values and restrict access to the runtime user. Export the variables in the shell used for deployment. Source only a trusted shell file.

```bash
set -a
. /opt/nova5/installation.env
set +a
export VLM_MODEL="${VLM_MODEL-gpt-6-astra}"
: "${VLM_MODEL:?Set a vision model before deployment}"
```

Set `VLM_MODEL` for both Pilot and the skill. The export above preserves the previous model for older installations. Verify image support and structured decisions before enabling motion with another model.

**Image privacy.** Pick and place send images to `VLM_BASE_URL`. Even with motion disabled, Pilot can forward a JPEG from `camera/snapshot` to the model. The gRPC call returns BGR pixels to its caller. Check the endpoint and field of view before requesting a snapshot.

Copy [settings.example.json](settings.example.json) to `NOVA5_SETTINGS` and [calibration.example.json](config/calibration.example.json) to `NOVA5_CALIBRATION_CONFIG`. Create the parent directories and the private operations directory first. Use a new installation directory for each robot. Fill in the controller host, camera identity, verified board dimensions, flange-to-TCP transform and both sets of measured workspace limits. A null value marks a missing measurement. The [calibration guide](https://github.com/mikequ95/nova5-support#calibrate) explains how to generate the intrinsics, hand-eye and plane files under the calibration directory. Keep the deployment's own private configuration when using those tools.

Choose the [calibrated board or measured XY bounds](skills/pick_return/README.md#installation-settings) and fill in the recorded home flange pose. Set the [flange and TCP bounds](../../primitives/arm/dobot_nova/README.md#installation-settings) in the private installation JSON before recording validation. Relative paths in this file resolve from its directory. Make `calibration_config` point to the same installation JSON as `NOVA5_CALIBRATION_CONFIG` and `operation_dir` match `NOVA5_OPERATION_DIR`. The arm, gripper and skill share this persistent directory, owned by the runtime user with mode `0700`. Keep task ownership checks enabled.

The deployment template has motion disabled. The separate calibration click tool accepts 1 to 20 mm/s. For pick, place and home, set the same whole-number speed in the installation and arm manifest (1 to 50 mm/s). The supplied deployment uses 50 mm/s and a 200-second arm timeout. The skill allows the longest supported arm timeout plus 15 seconds for preflight and cleanup. The [PGI settings](../../primitives/gripper/dh_pgi/README.md#installation) in the installation and gripper manifest must agree. The example uses 115200 baud, address 1, force 20%, speed 1% and a 0 to 0.080 m gap.

Keep `robonix/primitive/gripper/dh_pgi/prepare` in the gripper exports when adapting [soma.yaml](soma.yaml). Rebuild the PGI and pick skill together. Starting Robonix leaves the PGI settings untouched. Clear the entire jaw travel before requesting a pick. Normal initialization can move the jaws before the PGI applies and verifies the configured force and speed.

The arm checks the observation settings in [robonix_manifest.yaml](robonix_manifest.yaml) against the installation. The [arm stop check](../../primitives/arm/dobot_nova/README.md#command-checks) uses measured joint speeds independently of those settings.

Before the first box pick, measure the workspace and check at least three points excluded from the calibration fit. Set a positive tolerance before measuring. Include measurement uncertainty in the worst error. Keep motion disabled if the result exceeds the tolerance or remains unknown. Repeat the affected checks after changing the installation, calibration, TCP or workspace.

Keep the point count, worst error, tolerance and operator notes in the site acceptance record. The optional `record-validation` command also updates the installation JSON. Run it before initialization or restart the cooperating packages together after using it. The migrated skill checks the active calibration and does not read the report. The standalone click tool still requires its own validation report.

### Moving from the standalone deployment

The PGI now has its own instance, `nova5_gripper`. Migrate normalized `hand` clients to `gripper/info`, `gripper/move` and `gripper/state` or `gripper/get_state`. Convert a normalized position `p` to metres with `min_opening_width_m + p * (max_opening_width_m - min_opening_width_m)`. The skill uses the same [calibrated openings](../../primitives/gripper/dh_pgi/README.md#installation) as the gripper. Each move sends one target. Unless the installation sets [`max_travel_raw`](../../primitives/gripper/dh_pgi/CAPABILITY.md#standard-capabilities), standalone commands allow 20 ticks (1.6 mm here) and managed tasks allow 1000 ticks (80 mm here).

Replace the combined `nova5_hardware/status` call with `arm/dobot_nova/status` on `nova5_arm` and `gripper/dh_pgi/status` on `nova5_gripper` under the `robonix/primitive/` prefix. Track the two sessions independently. The shared client and device guards require the same host and runtime user.

## Model and feedback

The 115 × 160 × 9 mm white adapter measures 115 mm from the round tip to the outer crossbar edge. Its mounting line is 71 mm from the flange axis. The 174 mm flange-to-TCP offset includes the adapter. The camera optical frame is relative to the flange. Apply no extra plate offset.

After remounting, keep the reference model intact. Copy the URDF to `model/nova5_base.local.urdf` and update `wrist_rgb_optical_fixed` from the measured `T_flange_camera`. Convert millimetres to metres and express fixed-axis XYZ angles in radians. Copy `soma.yaml` to `soma.local.yaml` and set `urdf.path` to `./model/nova5_base.local.urdf`. In a copy named `robonix_manifest.local.yaml`, set `system.soma.robot_yaml` to `./soma.local.yaml`. The offline tests check the reference files only. For an authorized hardware session, select the local manifest with `rbnx boot -f robots/dobot-nova5/robonix_manifest.local.yaml`. Boot connects to devices.

The URDF includes the arm and adapter. Check clearance for the camera housing, gripper body and fingers on the installed hardware. The zero effort and velocity fields come from the upstream model. See [third-party notices](THIRD_PARTY.md) for the Dobot MIT terms and the adapter license.

Soma serves the model. Read live arm and gripper feedback over gRPC.

When using `rbnx ask --json`, check `batch_result.any_failed` and confirm the expected actions and final task state. The command can exit with status 0 even when a skill fails.

The skill reports log paths relative to `artifacts_dir`. With the example settings, look for `.artifacts/skill-runs/<folder>/run.log` beside the settings file. Resolve a relative `artifacts_dir` from that file's directory. Keep `task-state.json` and the images under `nova5_rgb/` until the task ends.

## Hardware acceptance

Record the software revision, controller firmware, PGI settings, camera profile, calibration revision and results for each installation.

1. Review the local settings with the operator. Verify the independent stop, mounting, calibration and work area under the site's commissioning procedure. Keep motion disabled for the first checks.
2. With no motion requested, compare all six measured joints and the tool pose with the controller. Check the PGI status and raw position against the device. Verify the calibrated RGB resolution and optical frame. Check that idle arm feedback covers the [camera read](primitives/wrist_camera/README.md).
3. Only after separate operator authorization for motion, follow the [skill prerequisites](skills/pick_return/README.md). Check [each action](skills/pick_return/CAPABILITY.md) separately. For pick, confirm PGI contact and compare the image after the [configured lift](skills/pick_return/README.md#grasp-heights) with the actual box position. For place, verify the recorded location, release and retreat. For home, verify the final flange pose and an empty gripper. Wait for a successful terminal status at every step.
4. Stop on any fault, session change or disagreement with the physical state. Preserve the task journal and ownership records for operator recovery.

## Hardware results

On 2026-12-29, both runs completed `pick`, `place` and `home`. Each run used seven wrist images. The visual checks confirmed the 30 mm lift and placement at the recorded location. The PGI reported contact during pickup and fully open jaws after release.

| Start (UTC+8) | Pick moves | Place moves | Home moves | PGI contact (ticks) | Home TCP error (mm) |
| ------------- | ---------: | ----------: | ---------: | ------------------: | ------------------: |
| 02:53         |          8 |           3 |          5 |                 431 |               0.093 |
| 03:01         |          8 |           3 |          4 |                 427 |               0.091 |

Home TCP error is the Euclidean distance between the requested and reported final TCP positions.

- Host — Ubuntu 22.04 x86_64, Python 3.12.
- Arm — Nova5, V4 controller, 174 mm TCP offset along flange Z, 50 mm/s commanded speed.
- Camera — Orbbec Gemini 336L, 1280 × 720 RGB at 15 fps.
- Gripper — DH PGI, dedicated serial line, 20% force and 30% speed. The example defaults to 1% speed.

### Offline replay with nova5-support v0.3.0

Both recorded runs completed pick, place and home in simulation. The replay used the 14 original wrist images, saved model decisions and recorded device feedback. It checked the stage order and compared all 31 planned TCP targets with the original commands. Position differences stayed below 0.007 mm and orientation differences below 0.001°.

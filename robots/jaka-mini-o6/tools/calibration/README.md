# JAKA Mini 2D hand-eye calibration bench (tools/calibration)

A calibration tool that drives the hardware directly from the host. Two entry points coexist:

- **Web station** (recommended, `station/`, default `:8080`): intrinsics → hand-eye → measure_z → verify pages, button-driven, ported from the `robot-agilex-robonix` station (the shared layer `common/` is unchanged; the arm side is JAKA).
- **Legacy CLI tool** (`calibrate_handeye_2d.py`, cv2 window mirrored to `:8079`): kept as the fallback path.

Both share the artifact files under `intrinsics-data/` and `artifacts/` and interoperate.

Host-direct calibration tool: **click on the image → hold the end-effector free button and drag the gripper tip to that point → press Space to record**. Once enough points are collected, RANSAC fits a homography from "pixels → arm base plane", which is the `homography_matrix` consumed by `jaka_pick`. On headless machines the image is served to a browser (Flask MJPEG, `:8079`).

- **Arm**: connects directly to the controller (IP from the manifest `jaka_arm` → `config.ip`, jkrc); the driver is not shipped with this tool and reuses the `JakaDriver` from the arm package `primitive-jaka-mini_with_linker_hand_o6-arm_hand-rbnx`.
- **Camera**: host `pyorbbecsdk` connects directly to the Gemini 336L, **pinned at 1280×720** (the same pixel convention as the runtime camera primitive; falling back to the default profile prints a loud warning — that means the calibration is invalid).
- **Intrinsics**: `intrinsics-data/` is not checked in (the values match `camera_matrix`/`dist_coeffs` in the manifest); after the first clone or a camera swap, save the manifest values as `intrinsics-data/{camera_matrix,dist_coeffs}.npy` (numpy arrays with shapes 3×3 / `(8,)`). This tool **does not calibrate intrinsics**.

## Web station (station/)

```bash
bash tools/calibration/setup_venv.sh      # reuses an existing .venv (flask/scipy etc. already included)
cd tools/calibration
.venv/bin/python station/app.py --port 8080
# open http://<host-ip>:8080 in a browser
```

It also requires robonix to be stopped, the e-stop at hand, and the workspace clear; exit with Ctrl-C (not kill). Prerequisite: the Orbbec camera needs the udev rule, otherwise the camera fails to open (same symptom as the `rbnx boot` camera timeout):

```bash
sudo bash rbnx-boot/cache/primitive-orbbec-camera-rbnx/src/OrbbecSDK_ROS2/orbbec_camera/scripts/install_udev_rules.sh
```

The pages:

| page       | what it does                                                                                                                                                       | artifacts                                                          |
| ---------- | ------------------------------------------------------------------------------------------------------------------------------------------------------------------ | ------------------------------------------------------------------ |
| intrinsics | capture chessboard images → solve K/D → "write to manifest" writes `camera_matrix` / `dist_coeffs`; or "import intrinsics from manifest" keeps the manifest values | `intrinsics-data/{camera_matrix,dist_coeffs}.npy` + both manifests |
| hand-eye   | click image → hold free button and align the gripper tip → record → release → back to start pose; fit after ≥4 points                                              | `artifacts/2d_homography.npy` etc. + report                        |
| measure_z  | fingertip-touches-table z with the six-finger 0.2 hand pose; also lets you enter grasp/hover z → write to manifest                                                 | `artifacts/heights.json`                                           |
| verify     | click a point → the arm tip moves there; eyeball the landing                                                                                                       | none                                                               |

Height rules on the measure_z page:

- **desktop z**: TCP z when the fingertip just touches the table (six-finger 0.2 hand pose), written to `desktop_height` (used by place).
- **grasp z / hover z**: the hand is open when grasping, so the fingertip position differs from the 0.2 hand pose; the page therefore has two separate inputs, prefilled via "fill manifest values" and written by the same "write to manifest" click into `grasp_pose[2]` / `hover_pose[2]`.

Writes are **line-level replacements**: only these three z values change; manifest comments and x/y/rpy are kept verbatim.

The intrinsics page's "write to manifest (K / D)" works the same way: it writes the K/D from `intrinsics-data/` back into both manifests' `skill: name: jaka` section at line level (K stays multiline, D keeps its original style, comments untouched); it refuses to write when the solved result is deemed implausible (focal length clearly inconsistent with image width).

Key points:

- "One click" means the web button (record / fit / move there / solve); **acquisition is still manual drag teaching** — the agilex reference implementation has no automatic point collection either.
- The hand-eye page is guarded by intrinsics: it cannot start without intrinsics (the image must be undistorted first, matching runtime). When the manifest already has AIIT intrinsics, click "import intrinsics from manifest" on the intrinsics page.
- Start pose = `CalibArm.prepare_for_manual_teach()` (xyz from manifest `skill.jaka.config.hover_pose`, gripper down), matching the legacy tool; if automatic return fails, drag the arm back to the observation pose with the free button.
- Every page has "end this step (release camera/arm)" at the bottom: while the station holds the camera, `rbnx boot`'s camera primitive fails the whole stack after the 30 s sentinel timeout. **Note this disconnects the controller and homes the arm** (the same teardown path as exiting the legacy tool with ESC); confirm nobody is near the arm before clicking.
- Hand-eye fit and intrinsics still require manual confirmation before entering the manifest: the hand-eye page gives a **ready-to-paste YAML block** that still has to be hand-copied into `robonix_manifest.yaml` and `robonix_manifest.local.yaml` (hand-eye does not edit the manifest); intrinsics can be applied with "write to manifest (K / D)".
- Ports: web station `8080`, legacy CLI cv2 mirror `8079`; both may run at once (but hardware is still exclusive).

Hardware exclusivity inside the pages is managed by `Rig`: only one step can use the camera/arm at a time; other steps show who holds it, and you can force takeover.

During calibration **robonix must be stopped** (camera/controller used exclusively; jkrc is used directly, so the `motion_enabled` gate does not apply), with the e-stop at hand and the workspace clear.

```bash
bash tools/calibration/setup_venv.sh    # requires Python 3.10: jkrc.so is a 3.10 extension
cd tools/calibration
.venv/bin/python calibrate_handeye_2d.py                # default = calibrate
.venv/bin/python calibrate_handeye_2d.py --mode test    # verify only
.venv/bin/python calibrate_handeye_2d.py --mode calibrate_board   # chessboard
# open http://<host-ip>:8079 in a browser
```

## Three modes

| Mode                  | What it does                                                                                                                                                                        | Artifacts (`artifacts/`)                                       |
| --------------------- | ----------------------------------------------------------------------------------------------------------------------------------------------------------------------------------- | -------------------------------------------------------------- |
| `calibrate` (default) | click on the image → drag the arm to the point → press Space to record (≥4 points; ≥6 spread out recommended) → ESC to fit → print errors + automatic verification                  | `2d_image_points.npy`, `2d_end_poses.npy`, `2d_homography.npy` |
| `calibrate_board`     | lock the chessboard with Enter, then teach the 9 corner points as prompted; `--capture-count` stitches multiple rounds (`--pattern-cols/rows` take the **number of inner corners**) | the above + 3 more files including `2d_robot_points.npy`       |
| `test`                | load the existing matrix, click on the image → the arm moves to the mapped point (z = `default_desktop_height`)                                                                     | none                                                           |

The image is **already undistorted**; keep the gripper vertical to the table while dragging the arm (tilt is the main source of error).

## How artifacts get into the deployment manifest

The tool prints **ready-to-paste YAML lines** to hand-copy into `homography_matrix` under `skill: name: jaka` — **both `robonix_manifest.yaml` and `robonix_manifest.local.yaml` must be updated**; error output is for the record only. `camera_matrix` / `dist_coeffs` and `desktop_height` (measured by hand, must equal config's `default_desktop_height`) are **not produced** by this CLI; the manifest values are authoritative, and the web station's "import intrinsics from manifest" generates the `.npy` files (`intrinsics-data/` is not checked in).

## Arm package dependencies

Need a package root containing `jaka_arm/driver.py`, probed in order: config `jaka_arm_package_path` → `../primitive-jaka-mini_with_linker_hand_o6-arm_hand-rbnx` (sibling of the deploy root) → `../primitive-jaka-mini_with_tg9801_gripper-arm_gripper-rbnx` (legacy arm package) → `rbnx-boot/cache/*/` → other sibling directories of the deploy root; when nothing is found the attempted paths are listed (run `bash build.sh` or `rbnx boot` first to bring the packages into the cache).

## Behaviour notes (intentional)

Startup **does not home**: the first action after connecting is the prepare pose `[0.2, 0, 0.25]`; do not treat it as a fault.

**Kept on purpose, do not "tidy up"**: the dead code `make_board_index_points` / `test_homography`; in board mode ESC raises an uncaught KeyboardInterrupt (cleanup goes through `finally`, so the traceback is expected); `2d_reference_robot_points.npy` is written redundantly (legacy behaviour).

## Field notes

- During manual point collection you **must hold down the end-effector free button**; software drag mode times out and locks itself, so it is not used.
- **Do not stop the tool with kill** (UVC is not released → "opens but produces no frames"); exit with ESC, and unplug/replug USB if it hangs.
- A gripper read takes about 1.3 s (RS485 half-duplex), so slow motion is normal; the Orbbec SDK writes `Log/` into the cwd (git-ignored).
- Do not run the tool with the repo-root `.venv` (numpy 1.23/grpcio) or pyenv 3.11 — jkrc.so only accepts 3.10.

## Real-hardware status

The 10-point dataset from 2026-09-23 (the current manifest values) was collected on this arm; reprojection error 1.1–6.9 mm, mean 4.5 mm. On 2026-10-13 this tool passed preflight: camera 1280×720@30; the full CalibArm chain (connect / prepare millimetre-accurate / home / power off); `--mode test` clicking (629, 219) → `(0.1858, 0.3229, 0.125)` landed accurately on visual inspection. Not recalibrated on site (the manifest is unchanged); the acquisition loop of `--mode calibrate` is to be verified and recorded at the next on-site recalibration.

Third-party code attribution is in `NOTICE`.

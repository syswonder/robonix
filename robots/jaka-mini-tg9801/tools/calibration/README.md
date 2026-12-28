# JAKA Mini 2D hand-eye calibration bench (tools/calibration)

A small calibration tool that drives the hardware directly from the host: **click on the image → hold the end-effector free button and drag the gripper tip to that point → press Space to record**. Once enough points are collected, RANSAC fits a homography from "pixels → arm base plane", and `export_calibration.py` converts it into the deployed `config/grasp/calibration.json`. On headless machines the image is served to a browser (Flask MJPEG, `:8079`).

- **Arm**: connects directly to controller `10.5.5.100` (jkrc); the driver is not shipped with this tool and reuses the main repo's arm package `primitives/arm/jaka_mini` (`JakaDriver`); the gripper driver lives in `primitives/gripper/tg9801`.
- **Camera**: host `pyorbbecsdk` connects directly to the Gemini 336L, **pinned at 1280×720** (the same pixel convention as the runtime camera primitive; falling back to the default profile prints a loud warning — that means the calibration is invalid).
- **Intrinsics**: `intrinsics-data/` is not checked in (the values match `camera.K/D` in `config/grasp/calibration.json`); after the first clone or a camera swap, save the `calibration.json` values as `intrinsics-data/{camera_matrix,dist_coeffs}.npy` (numpy arrays with shapes 3×3 / `(8,)`; 5 coefficients are padded to 8 with the last 3 set to 0). This tool **does not calibrate intrinsics**.

## Running

**robonix must be stopped** during calibration (the camera and controller are used exclusively; jkrc is used directly, so the `motion_enabled` gate does not apply). Keep the e-stop at hand and clear the workspace.

```bash
bash tools/calibration/setup_venv.sh    # requires Python 3.10: jkrc.so is a 3.10 extension
cd tools/calibration
.venv/bin/python calibrate_handeye_2d.py                # default = calibrate
.venv/bin/python calibrate_handeye_2d.py --mode test    # verify only
.venv/bin/python calibrate_handeye_2d.py --mode calibrate_board   # chessboard
.venv/bin/python export_calibration.py                  # npy artifacts -> calibration.json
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

The calibration artifacts are `artifacts/2d_homography.npy` (pixels → arm base XY, **metres**) and `intrinsics-data/*.npy`. Run:

```bash
.venv/bin/python export_calibration.py
```

By default it reads the files above and the existing `config/grasp/calibration.json` template (the template provides orientation and other metadata), and updates:

- `pixel_to_xy`: written in millimetres (`diag(1000,1000,1) @ H`);
- `camera.K` / `camera.D`: taken from `intrinsics-data/*.npy`; distortion is always padded to 8 coefficients;
- `camera_key`: only updated when `--camera-key` is supplied; if K/D changed relative to the template and `--camera-key` was not supplied, the script refuses to export. After swapping the camera or intrinsics, take the `actual` fingerprint from the camera activation failure message, re-export with `--camera-key <sha256>`, and also set `expected_camera_key` in `robonix_manifest.yaml` to the same value (the script warns when they differ);
- `valid_pixel_polygon`: when the homography changes, it is recomputed via "old matrix → robot plane → new matrix inverse mapping" to keep the same physical valid region; when the resolution changes, use `--image-size WIDTH HEIGHT` to sync `image_size` and `camera.width/height`;
- `z_mm`: taken from `default_desktop_height` in this tool's `config.yaml` (measured by hand);
- `max_error_mm` / `accepted`: uses the robot point / end pose file that is closest in mtime to the image point file and has a matching point count; when cv2 is available it computes the maximum reprojection error over RANSAC inliers (same convention as the calibration tool); `accepted = max_error_mm <= --max-error-mm` (default 10 mm, aligned with the `tabletop` profile). When the point files are missing, `accepted` is set to `false` and a warning is printed.

The output overwrites the template by default; use `--output` to choose another path. The camera primitive's `expected_camera_key` in the manifest must equal `camera_key` in `calibration.json`; on activation the camera generates a fingerprint from the actual device's serial number, intrinsics, resolution, format and processing mode and compares it; any mismatch fails activation immediately.

## Package dependencies

Two package roots are needed. Each is probed in order: the configured path → the main-repo primitive under `${ROBONIX_SOURCE_PATH}` → `rbnx-boot/cache/*/`:

- arm package with `jaka_arm/rs485.py`: config `jaka_arm_package_path`, `${ROBONIX_SOURCE_PATH}/primitives/arm/jaka_mini`;
- gripper package with `jaka_gripper/gripper.py`: config `jaka_gripper_package_path`, `${ROBONIX_SOURCE_PATH}/primitives/gripper/tg9801`.

When `ROBONIX_SOURCE_PATH` is unset, the main-repo root is found by walking up from this tool's directory. When nothing is found, the attempted paths are listed (run `bash build.sh` or `rbnx boot` first to bring the packages into the cache). The calibration tool reuses the arm package's `JakaDriver` + `Rs485Transport` and the gripper package's `Tg9801Gripper`, sharing one jkrc session and not opening a second controller connection.

## Behaviour notes (intentional)

Startup **does not home**: the first action after connecting is the prepare pose `[0.2, 0, 0.25]`; do not treat it as a fault.

**Kept on purpose, do not "tidy up"**: the dead code `make_board_index_points` / `test_homography`; in board mode ESC raises an uncaught KeyboardInterrupt (cleanup goes through `finally`, so the traceback is expected); `2d_reference_robot_points.npy` is written redundantly (legacy behaviour).

## Field notes

- During manual point collection you **must hold down the end-effector free button**; software drag mode times out and locks itself, so it is not used.
- **Do not stop the tool with kill** (UVC is not released → "opens but produces no frames"); exit with ESC, and unplug/replug USB if it hangs.
- A gripper read takes about 1.3 s (RS485 half-duplex), so slow motion is normal; the Orbbec SDK writes `Log/` into the cwd (git-ignored).
- Do not run the tool with the repo-root `.venv` (numpy 1.23/grpcio) or pyenv 3.11 — jkrc.so only accepts 3.10.

## Real-hardware status

The 10-point dataset from 2026-09-23 (the current values in `config/grasp/calibration.json`) was collected on this arm; reprojection error 1.1–6.9 mm, mean 4.5 mm. On 2026-10-13 this tool passed preflight: camera 1280×720@30; the full CalibArm chain (connect / prepare millimetre-accurate / home / power off); `--mode test` clicking (629, 219) → `(0.1858, 0.3229, 0.125)` landed accurately on visual inspection. Not recalibrated on site (the manifest is unchanged); the acquisition loop of `--mode calibrate` is to be verified and recorded at the next on-site recalibration.

Third-party code attribution is in `NOTICE`.

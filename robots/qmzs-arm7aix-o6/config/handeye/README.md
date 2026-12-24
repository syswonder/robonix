# config/handeye/ - hand-eye calibration outputs (this directory is not committed)

`qmzs_grasp` reads the calibration through two paths in the manifest:

| File                     | Contents                                                                                                  | Purpose                                                                                                                 |
| ------------------------ | --------------------------------------------------------------------------------------------------------- | ----------------------------------------------------------------------------------------------------------------------- |
| `calibration.json`       | Desktop homography matrix (undistorted pixels -> base_link XY, meters) + camera intrinsics + valid region | `pixel_to_pose` / `pick` convert image coordinates to base coordinates                                                  |
| `grasp_orientation.json` | Target flange Z (meters) + quaternion xyzw (base_link)                                                    | Fixed grasp height and orientation; falls back to `default_z_m` / `default_quaternion_xyzw` in the manifest when absent |
| `image_to_robot_xy.npy`  | Backup of the homography matrix in `calibration.json`                                                     | Exported by the calibration tool; can be kept for reference                                                             |

## How to generate

1. Use handeye-calibration to calibrate the camera intrinsics and the desktop plane for this machine;
2. The camera resolution must be **640x480@15 MJPG** (consistent with the `orbbec_camera` configuration in `robonix_manifest.yaml`), otherwise the pixel coordinates and the homography matrix will not match;
3. Export the files above and copy them into this directory (keep the filenames unchanged, or change `calibration_path` / `orientation_path` in the manifest);
4. The skill reloads automatically based on file mtime, so no code change is needed after recalibration.

## Why they are not committed

Calibration results are tightly coupled to the on-site mounting geometry and become invalid when you switch machines or move the camera; publishing them would mislead readers about the grasping parameters. `.gitignore` already ignores `*.json`, `*.npy`, and `*.yaml` in this directory; it is correct as long as `git status` stays clean.

Before calibration: `detect_object`, `snapshot`, and `calibration_status` work; `pixel_to_pose` and `pick` report explicit errors.

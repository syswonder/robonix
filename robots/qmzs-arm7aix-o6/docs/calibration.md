# Hand-eye calibration (fixed camera + desktop calibration plane)

Grasping in this deployment uses the **2D homography** approach: the camera is fixed, and a calibrated plane on the desktop maps RGB pixels `(u, v)`
to XY (in meters) in the base frame `base_link`; Z and orientation come from fixed values specified on site. Calibration therefore only needs "camera intrinsics + desktop plane";
no hand-eye matrix solve is required.

## Prerequisites

- The camera resolution matches the manifest: **640x480@15 MJPG** (`color_*` of `orbbec_camera` in `robonix_manifest.yaml`);
  if the resolution is changed, you must recalibrate, otherwise the pixels and the homography matrix will not match.
- Do not run `./start.sh` during calibration: the calibration web page holds the U2CAN serial port and the Orbbec camera exclusively, and running both at the same time will fail.
- The arm may stay still or be powered off (fixed-camera calibration does not depend on arm motion), but the desktop plane must coincide with the actual grasping plane.

## Steps

1. **Camera intrinsics**: capture images at multiple poses with a checkerboard/calibration board to calibrate `fx, fy, cx, cy` and the distortion coefficients.
   The reprojection error across repeated calibrations should stay stable at the sub-pixel level; if the error is large, check the flatness of the calibration board and the lighting.
2. **Desktop homography**: pick evenly distributed calibration points within the grasping plane (covering the four corners and the center of the workspace,
   typically >= 9 points), and record both the "pixel coordinates" and the "base XY (meters)" for each point.
   The contact point of the fingertip/calibration pin should lie within the plane; do not substitute the top of an object for the desktop point.
3. **Export**: copy `calibration.json` (homography + intrinsics + valid region), `image_to_robot_xy.npy`, and
   `grasp_orientation.json` (target flange Z + quaternion xyzw) exported from the hand-eye calibration web page into `config/handeye/`.
4. **Verify** (while `qmzs_grasp` is still `dry_run: true`):
   - `calibration_status`: confirm that the files are read and there are no parse warnings;
   - `detect_object` + `snapshot`: check whether the detection boxes and the annotated image fall on the target;
   - `pixel_to_pose`: manually pick 3-5 pixel points and compare them with the actual base coordinates; the residual should be <= 5 mm;
   - Once confirmed, set `qmzs_grasp.config.dry_run` in the manifest to `false` and boot again.
5. **Record**: write the calibration date, camera serial number (if any), residuals, and the pixel/coordinate pairs used for verification into
   [`validation.md`](validation.md).

## When recalibration is required

- The camera position, angle, lens focal length, or resolution changes;
- The desktop height changes or you switch workbenches;
- The robotic arm base is disassembled/reassembled or you switch machines;
- The `pixel_to_pose` residual grows noticeably (> 1 cm).

## Files are not committed

`config/handeye/*.json`, `*.npy`, and `*.yaml` are ignored in `.gitignore`. Calibrate on site for each machine;
do not commit them to the repository (they would mislead readers about the grasping parameters).

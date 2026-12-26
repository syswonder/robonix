# AgileX Piper on RK3588

![AgileX Piper RK3588 deployment](assets/robot.jpg)

RK3588 deployment for an AgileX Piper arm, gripper and wrist mounted Orbbec Gemini 330 series camera. The manifest keeps the existing `piper_ctl`, camera, speech, and pick provider IDs and configuration. Device serial numbers, calibration and credentials must be supplied on the robot and are not committed.

## Main repository dependencies

The manifest points at packages in the Robonix source tree using `${ROBONIX_SOURCE_PATH}`. The shared Piper arm and Orbbec camera primitives are resolved from `primitives/arm/agilex_piper` and `primitives/camera/orbbec`; this deployment PR does not duplicate their source. The audio, client bridge, robot description and speech paths point to packages already in the main repository.

The generic `object_detect_for_arm`, `grasp_planning`, `arm_manipulation` and `pick` packages remain Git dependencies until their shared package PRs land. Their URLs and branches stay in the deployment manifest. They must be available to `rbnx build` when this profile is built.

## Configure and build

From the Robonix checkout root, copy the example files and edit the local deployment values:

```bash
cp robots/agilex-piper-pick/deploy/rk3588/config/manipulation/calibration.example.json \
  robots/agilex-piper-pick/deploy/rk3588/config/manipulation/calibration.local.json
cp robots/agilex-piper-pick/deploy/rk3588/config/manipulation/observation_pose.example.json \
  robots/agilex-piper-pick/deploy/rk3588/config/manipulation/observation_pose.local.json
cp robots/agilex-piper-pick/deploy/rk3588/config/manipulation/place_locations.example.json \
  robots/agilex-piper-pick/deploy/rk3588/config/manipulation/place_locations.local.json
```

Set the camera serial and USB-CAN serial in a gitignored local manifest, and set the VLM endpoint and credentials in the local manifest or runtime environment. Bring up the CAN interface at 1 Mbps and complete camera and hand-eye calibration before enabling arm motion. Empty serial fields in the committed manifest are intentional; pin the actual devices locally before boot.

```bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
rbnx build -f robots/agilex-piper-pick/deploy/rk3588/robonix_manifest.yaml
rbnx boot -f robots/agilex-piper-pick/deploy/rk3588/robonix_manifest.yaml
```

The Piper and Orbbec driver implementations are shared dependencies. This deployment does not vendor `OrbbecSDK_ROS2`, camera SDK binaries, model weights, or NPU runtime libraries. Obtain and install the supported Orbbec SDK through the driver package's documented upstream instructions.

## Validate

Run the main-repository build after the dependent primitive PRs are merged, then check camera color/depth and timestamped capture, measured Piper joint and gripper feedback, motion limits and stop behavior, and calibrated pick behavior on the RK3588 robot. A successful build does not validate physical grasping.

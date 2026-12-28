# Dobot Nova2

The deployment combines a Nova2 TCP arm, TG-9801 serial gripper and direct Orbbec SDK camera with shared arm_manipulation, grasp_planning and pick. Detection remains external at service-object-detect-for-arm-rbnx because its migration is deferred. The local Orbbec provider supports calibrated snapshots, hardware fingerprints, direct USB access and a Windows relay. The shared camera primitives do not provide that full interface, so this adapter stays in the robot. Soma points to the local Nova2 URDF. A deployment requiring TF publication can use the shared robot_description primitive.

## Source and dependencies

Migrated from https://github.com/syswonder/robot-dobot-nova2.git at `1fa04c4d0885a00ef0b0258854b7438af8232d2f` with the owner-authorized local standard-interface changes. Uses services/arm_manipulation (#452), services/grasp_planning (#453) and skills/pick (#454), all available in dev. The object-detection package remains a remote dependency.

## Runtime assets

Mesh binaries, scenes, maps and model weights are hosted in Robonix Hub. [assets.lock.json](assets.lock.json) records immutable versioned URLs, SHA-256 values and the installed paths. Run `python3 scripts/fetch-assets.py` before building. The installer verifies both cached and downloaded archives and restores the original runtime layout. Hub uploads require approval before their public URLs become available. Set ROBONIX_ASSETS_CACHE to share the verified download cache.

## Build and run

Run these commands from `robots/dobot-nova2`. Install uv, Python 3.11 and a current Robonix CLI. This deployment does not require ROS 2 or Docker.

```bash
export ROBONIX_SOURCE_PATH="$(git rev-parse --show-toplevel)"
python3 scripts/fetch-assets.py
bash scripts/install_components.sh
# Configure VLM credentials and review calibration before starting hardware.
bash scripts/boot.sh
```

The installer builds the deployment and installs the ONNX Runtime dependencies required by the default YOLO detector.

The arm SDK is downloaded at build time from official Dobot V3 and V4 commits with SHA-256 checks. Vendor source is installed only under rbnx-build/sdk. Calibration and deployment configuration remain local to this robot. Read the source-specific guides and capability descriptions before commanding motion. Hardware and full integration validation are scheduled after merge as required by the migration plan.

![Dobot Nova2](assets/robot.jpg)

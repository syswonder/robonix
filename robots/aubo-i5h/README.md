# AUBO i5H

AUBO i5H deployment using the shared ARCS arm primitive at ../../primitives/arm/aubo_arcs and a robot-local wave skill. The default manifest provides feedback only; deploy/motion/robonix_manifest.yaml adds command interfaces and wave. Source: https://github.com/syswonder/robot-aubo-i5h at bb8a829ee071339ac27fc07468b6b7221fb80c14.

![AUBO i5H](assets/robot.jpg)

## Requirements and build

Use Ubuntu 22.04, Python 3.10 and ROS 2 Humble. Install Robonix from the same monorepo checkout and run rbnx setup for that checkout. The SDK is pyaubo_sdk==0.26.0rc6, controller interface 0.26.0; official SDK source and installation details are documented in ../../primitives/arm/aubo_arcs/README.md. No SDK source or binaries are bundled.

~~~bash
export ROBONIX_SOURCE_PATH="$(pwd -P)"
cd robots/aubo-i5h
bash build.sh
mkdir -p .runtime
install -m 600 /path/to/private/sdk-credentials.json .runtime/sdk-credentials.json
bash start.sh
~~~

Create .runtime before installing the credential file if it does not exist. The private JSON file contains username and password; AUBO_RPC_CREDENTIALS can select a different file. Set host in both deployment manifests to the controller address. Instance aubo_arm, expected_model aubo_i5H, robot rob1, the calibrated URDF and motion limits are retained from the original deployment.

The build creates .venv, installs Python dependencies and builds the motion manifest, including wave. It does not start a deployment. Stop the active deployment before switching modes:

~~~bash
bash stop.sh
AUBO_ENABLE_MOTION=1 bash start.sh motion
~~~

Power and controller Runtime readiness are prepared at the control cabinet. The motion manifest uses joint interpolation, a 0.03 rad/s joint speed, a 0.05 rad command step and a 0.01 m TCP step limit. Wave defaults to +/-0.3 degrees and checks fresh measured feedback. This deployment does not configure a gripper.

The shared primitive accepts the preserved configuration and provides the same four ROS 2 arm topic contracts consumed by wave. Its i5H model profile and lifecycle are used; command and hardware behavior must be revalidated after merging.

## Optional visual meshes

model/aubo_i5H.urdf keeps this robot's calibrated joint origins, limits and TCP. Its visual and collision meshes are external assets. TF and URDF parsing do not require those files; rendering and mesh-based collision checks do. Restore all meshes before using either feature.

config/assets.json records aubo-i5h-meshes v1, its source, size and SHA-256. Its url is intentionally empty until the manual Hub upload is approved. Download the recorded ZIP, verify it, then extract it in model so it restores meshes/aubo_i5H/:

~~~bash
printf '%s  %s\n' 7d8195c81297d3a665fef393207ec6d9df228acb4f5e00da2fc9816f9a6bcd1f aubo-i5h-meshes-v1.zip | sha256sum -c -
unzip aubo-i5h-meshes-v1.zip -d model
~~~

The mesh archive is excluded from Git. Sources and license declarations, including the upstream's unspecified BSD variant, are listed in NOTICE.md.

## Verification

From the monorepo root:

~~~bash
python3 -m compileall -q robots/aubo-i5h/skills/wave/wave
rbnx build -f robots/aubo-i5h/robonix_manifest.yaml
rbnx build -f robots/aubo-i5h/deploy/motion/robonix_manifest.yaml
~~~

After merging, verify feedback-only startup first, then command rejection, disconnect/stop behavior and a supervised wave on the merged dev commit. Linux builds, ROS integration and physical motion have not been run during this Windows preparation.

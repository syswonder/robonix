# Elite LS65 arm primitive

Adapter for an Elite LS65 six-axis arm using an Elite CS controller. Other CS models are not hardware-validated by this package. Source: https://github.com/syswonder/primitive-elite-ls65-arm-rbnx at 88d8dc7de80fd22a4800cdc9f00d56d08f117efd. Package ID remains robonix.primitive.elite.ls65.arm.

## SDK and environment

Use Linux, ROS 2 Humble, colcon, Python 3.10 or newer and Robonix from the same monorepo checkout. The external Python SDK is https://gitee.com/elite-robots/Elite_Robots_CS_SDK_Python, pinned for this preparation at 451631a4e1f570d340e9f49e8b5dafdf18a76913. This pin records the provided checkout; it is not a claim of hardware validation. The vendor requires CS controller 2.13.4 or newer within 2.13.x, or 2.14.2 or newer within 2.14.x.

Follow the vendor's doc/BuildGuide/BuildGuide.en.md to build its wheel. That revision also requires a separately checked-out Elite_Robots_CS_SDK C++ repository, selected with -DELITE_CS_SDK_REPO=/path/to/Elite_Robots_CS_SDK. Record the C++ revision used for device validation; no validated C++ revision was supplied with the source package. Install the wheel in the same Python environment as Robonix, then verify python3 -c 'import elite_cs_sdk'. If using an external package directory instead, set ELITE_CS_SDK_PYTHON to the directory containing elite_cs_sdk. The installed package must include external_control.script. SDK source and compiled libraries are excluded from this package.

## Build and configure

```bash
export ROBONIX_SOURCE_PATH=/path/to/robonix
rbnx build -p "$ROBONIX_SOURCE_PATH/primitives/arm/elite_ls65"
```

Both manifest variants use scripts/build.sh and scripts/start.sh. The build generates MCP and ROS 2 interfaces and builds the IDL overlay. Include this package in a robot deployment using path: ${ROBONIX_SOURCE_PATH}/primitives/arm/elite_ls65. Configure joint_names, workspace, host and transport according to config.spec. Default motion_enabled is false; physical motion also requires ELITE_ENABLE_MOTION=1. Distinct arm instances need separate names and topic_prefix values.

A complete offline instance configuration is provided in config/sim.yaml:

```bash
rbnx start -p "$ROBONIX_SOURCE_PATH/primitives/arm/elite_ls65" --config "$ROBONIX_SOURCE_PATH/primitives/arm/elite_ls65/config/sim.yaml"
```

Start Atlas before starting the instance. Offline simulation exercises the adapter and does not model collisions or a physical safety controller.

## Interfaces

The default manifest retains the standard ROS 2 contracts robonix/primitive/arm/joint_states, end_pose, joint_command and pos_command. The default topic prefix is /elite_arm; TCP position uses metres and orientation uses ROS xyzw quaternions. Motion commands require the configured workspace and step limits. Device stop and disconnect behavior requires physical validation.

The legacy pick MCP API is isolated under robonix/primitive/elite_ls65/. Its methods are state, arm_capabilities, check_pose, native_move_pose, native_move_joints, native_motion_status and stop_motion. It uses package-local JSON request/response contracts; it is not the standard arm state stream. package_manifest.pick.yaml selects those MCP capabilities alone. The default manifest includes both transport sets.

Breaking change for legacy pick clients: replace the prefix robonix/primitive/arm/ with robonix/primitive/elite_ls65/ for those seven MCP methods. No aliases are registered under the old IDs because state conflicts with the monorepo's standard ROS 2 stream. The standard ROS 2 arm IDs and the package ID are unchanged. Existing external pick clients must be updated before use.

## Verification

```bash
python3 -m compileall -q primitives/arm/elite_ls65/elite_arm
rbnx validate primitives/arm/elite_ls65
rbnx build -p primitives/arm/elite_ls65
```

After merging, test feedback, joint limits, workspace rejection, stopping, disconnection and emergency stop on the LS65. This preparation has not built the native SDK, run ROS integration or exercised a physical arm. Record the merged commit, SDK revisions and controller version with the test results.

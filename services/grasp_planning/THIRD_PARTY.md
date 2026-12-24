# Provenance and licenses

Original implementation and locally defined composite interfaces use MIT (LICENSE). Robonix standard arm/gripper/hand/camera contracts are consumed through Atlas; their SDKs and device-driver source are not bundled in this package. Numeric and runtime dependencies are installed from requirements.txt under their own licenses. No network weights, credentials or robot-specific calibration are distributed.

Packaging conventions were checked against the community packages https://github.com/syswonder/service-grasp-geometry-rbnx and https://github.com/syswonder/skill-pick-depth-grasp-rbnx. Their implementation files were not copied. New composite contracts remain local extensions pending core review; publishing this source repository does not register them as core contracts.

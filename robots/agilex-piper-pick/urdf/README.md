# Piper description

The with-gripper model piper_description.urdf is the exact model previously supplied by both the Piper body and primitive-agilex-piper-description-rbnx. Soma reads it from ../soma.yaml. The matching no-gripper variant and Xacro files support the optional MoveIt configuration.

Model and mesh source: [primitive-agilex-piper-description-rbnx](https://github.com/syswonder/primitive-agilex-piper-description-rbnx), commit b0098548bd87bbe1bdfa2507834c3c067d5428ad. The mesh files match [agilexrobotics/piper_ros](https://github.com/agilexrobotics/piper_ros) at 017ffefa64511bc6325bd77ddc4e16065c152051 and retain its MIT license.

The shared Robot Description primitive publishes the Soma-owned model. The install-only ROS package here exposes package://piper_description/meshes/... to ROS visualization and MoveIt. Build it with colcon build --base-paths <body>/urdf --packages-select piper_description in a ROS workspace, then source that workspace's install overlay. MoveIt builds the same package in its own overlay, using the body resources.

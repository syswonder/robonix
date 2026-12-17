# A2 description source

`urdf/a2.urdf` and `meshes/` are copied from Unitree's `unitree_ros/robots/a2_description` at the locally inspected checkout. `LICENSE.unitree` preserves the upstream BSD-3-Clause terms. This package does not yet publish `robot_description` or TF.

The official model includes camera and front/rear lidar links, but their transforms are unverified for the target A2 configuration. Inspect mesh URI resolution, compare the sensor inventory, and measure transforms before enabling a ROS publisher.

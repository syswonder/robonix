# Standalone calibration tools

These tools connect directly to the arm and camera without Robonix or ROS. Stop rbnx boot before running them so only one process owns each device. Install the robot requirements first, including the external LeRobot package and the official Orbbec wheel.

Edit tools/config.yaml to set arm_port and the tool-specific offsets. Grasp settings are loaded from skills/roboarm_grasp/config/config_zh.yaml. The tool offsets differ from the deployment offsets in the source snapshot; measure them for the current setup rather than copying one set over the other.

Run these commands from this directory:

```bash
python3 orb_camera.py
python3 calibrate_offset.py
python3 control_by_pos.py
python3 calibrate_handeye_2d.py --mode calibrate
python3 calibrate_handeye_2d.py --mode test
python3 detect_yolo.py
python3 classify_and_grasp.py --once
```

During offset calibration, place the arm at its zero position and copy the five measured angles to the deployment arm_offset. For hand-eye calibration, select an image point, move the gripper to the corresponding point on the table and press Space to record. Collect at least four pairs, preferably ten across the working area, then press Esc to fit the homography. The matrix is saved under skills/roboarm_grasp/assets/hand_eye/. Test it before grasping.

Keyboard control uses W/S for forward/backward, A/D for left/right, Space/Shift for vertical motion, Z/C for rotation, Q/E for gripper opening/closing and Esc to exit. Check each script's --help for its supported arguments. Calibration and motion commands require supervision and a clear workspace.

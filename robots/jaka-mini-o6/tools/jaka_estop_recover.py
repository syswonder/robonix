# Description: Arm recovery after an emergency stop. Run this script after the e-stop is released (knob pulled up):
# clear errors -> power on -> enable -> after manual confirmation, slowly return Home.
#
# Same lineage as AIIT-Roboarm/tools/jaka_estop_recover.py; the only difference is
# dependency resolution: it talks to the controller with bare jkrc (not through
# robonix, so the motion_enabled gate does not apply) — robonix should be stopped
# during recovery. The arm driver is not shipped with this tool: the arm package
# probe reuses tools/calibration/calib_arm (jkrc SDK becomes available through the
# in-package platform loader), and the controller IP comes from the manifest
# primitive: name: jaka_arm → config: ip (utils.deploy_manifest.read_arm_ip).
# Run with the calibration venv (Python 3.10; jkrc.so only accepts 3.10):
#   tools/calibration/.venv/bin/python tools/jaka_estop_recover.py
import os
import sys
import time

CALIB_ROOT = os.path.join(
    os.path.dirname(os.path.abspath(__file__)), "calibration"
)
sys.path.insert(0, CALIB_ROOT)

# Importing calib_arm performs the arm package probe, sys.path injection and the
# in-package jkrc platform loader, so jkrc is ready afterwards; if the arm package
# is missing it gives remedial guidance (the jkrc binary lives in the arm package
# and is not shipped with this tool).
import calib_arm  # noqa: F401
import jkrc
from utils.deploy_manifest import read_arm_ip, read_shutdown_home_joints

ABS = 0  # jkrc absolute motion
HOME_SPEED_RAD_S = 0.3  # homing speed; slow so an abnormal post-e-stop pose doesn't sweep into objects


def main():
    arm_ip = read_arm_ip()
    robot = jkrc.RC(arm_ip)
    ret = robot.login()
    if ret[0] != 0:
        raise ConnectionError(f"JAKA controller login failed ({arm_ip}): {ret}")
    print(f"Connected to controller {arm_ip}")

    print("Clearing error state...")
    robot.clear_error()
    time.sleep(1)

    # An e-stop usually cuts all power; if already powered, calling it again is harmless (only returns a non-zero status code)
    print("Powering on...")
    ret = robot.power_on()
    while ret[0] != 0:
        print(f"power_on returned code: {ret[0]} (non-zero)")
        ans = input(
            "Make sure the e-stop button is released (pull the knob up clockwise); "
            "press Enter to retry after releasing it, or enter s to skip if you are sure it is released: "
        )
        if ans.strip().lower() == "s":
            break
        robot.clear_error()
        time.sleep(1)
        print("Retrying power on...")
        ret = robot.power_on()
    time.sleep(1)

    print("Enabling...")
    ret = robot.enable_robot()
    while ret[0] != 0:
        print(f"enable_robot returned code: {ret[0]} (non-zero)")
        ans = input(
            "Make sure the e-stop is released and power-on succeeded; "
            "press Enter to retry after handling it, or enter s to skip if everything looks fine: "
        )
        if ans.strip().lower() == "s":
            break
        robot.clear_error()
        time.sleep(1)
        print("Retrying enable...")
        ret = robot.enable_robot()
    time.sleep(1)

    home = read_shutdown_home_joints()  # manifest primitive: jaka_arm → shutdown_home_joints (radians)
    input(f"\nAfter confirming the path for the arm to return Home is clear, press Enter (it will home slowly to {[round(v, 4) for v in home]} rad)...")
    ret = robot.joint_move(home, ABS, True, HOME_SPEED_RAD_S)
    if ret[0] != 0:
        print(f"Failed to return Home, error code {ret[0]}, motion state: {robot.get_motion_status()}")
    else:
        print("Returned to Home.")

    print("Disabling and powering off...")
    robot.disable_robot()
    time.sleep(0.5)
    robot.power_off()
    robot.logout()
    print("Recovery complete; the arm is disabled and powered off.")


if __name__ == "__main__":
    main()

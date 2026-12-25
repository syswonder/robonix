#!/usr/bin/env python3


from __future__ import annotations

import sys
import time
from pathlib import Path

sys.path.insert(0, str(Path(__file__).resolve().parent))
from lib.bootstrap import setup

setup()

from lib.lerobo_arm import LeroboArm


def main() -> None:
    arm = LeroboArm()
    arm.disable_torque()
    print("Place the arm at zero manually and read the raw joint angles (degrees); press Ctrl+C to exit.")
    print("Copy the readings into arm_offset in robonix_manifest.yaml.")
    try:
        while True:
            print("=" * 10)
            raw_angles_deg, _ = arm.get_raw_joint_angles()
            if raw_angles_deg is not None:
                for angle_deg in raw_angles_deg:
                    print(f"  - {angle_deg:.2f}")
            time.sleep(0.1)
    except KeyboardInterrupt:
        pass
    finally:
        arm.disconnect_arm()


if __name__ == "__main__":
    main()

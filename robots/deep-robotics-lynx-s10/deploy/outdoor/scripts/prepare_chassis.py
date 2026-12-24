#!/usr/bin/env python3
"""Operator CLI for the chassis primitive."""
from pathlib import Path
import sys

REPO = Path(__file__).resolve().parents[5]
sys.path.insert(0, str(REPO / 'primitives/chassis/deep_robotics_lynx_s10/ros2'))
from lynx_chassis.prepare import main

if __name__ == '__main__':
    sys.exit(main())

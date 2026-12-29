# SPDX-License-Identifier: MulanPSL-2.0
"""Check the deployed calibration chain without opening any devices."""
from pathlib import Path

from nova5_wrist.calibration import load_calibration


if __name__ == "__main__":
    import argparse

    parser = argparse.ArgumentParser(description=__doc__)
    parser.add_argument("config", type=Path)
    load_calibration(parser.parse_args().config)
    print("Calibration files are consistent. Hardware has not been verified.")

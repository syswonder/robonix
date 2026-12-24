# Description: step list — app.py builds navigation and home cards in this order (also the recommended workflow).
#
# intrinsics → hand-eye → measure_z → verify: calibrate intrinsics first (hand-eye uses the undistorted image), then hand-eye;
# measure_z records the fingertip-touches-table z (= manifest desktop_height); finally let the arm do a real verify pass.
# Intrinsics and measure_z are independent entries: when the manifest already has intrinsics, click Import intrinsics from manifest on the intrinsics page.
from steps.handeye import HandeyeStep
from steps.intrinsics import IntrinsicsStep
from steps.measure_z import MeasureZStep
from steps.verify import VerifyStep

STEP_CLASSES = [
    IntrinsicsStep,   # 1. intrinsics K/D
    HandeyeStep,      # 2. hand-eye homography (image already undistorted)
    MeasureZStep,     # 3. measure_z: fingertip-touches-table z → desktop_height
    VerifyStep,       # 4. verify: click a point, arm tip goes there
]

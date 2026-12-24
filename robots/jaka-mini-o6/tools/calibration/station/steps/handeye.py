# Description: this deployment's hand-eye step — binds the shared implementation (common/steps/handeye.py) to the artifact paths.
#
# The camera is fixed overhead: returning the arm to the start pose just gives the operator a fixed starting point; the image is unaffected.
# The start pose is CalibArm's prepare pose (xyz from manifest skill.jaka → hover_pose, gripper down),
# matching the legacy CLI tool; teaching is dragging with the end-effector free button held.
import paths
from common.steps.handeye import HandeyeStep as _HandeyeStep


class HandeyeStep(_HandeyeStep):
    paths = paths
    desc = ("Click a visible point on the table in the image → hold the end-effector free button and drag the gripper tip to it → "
            "click Record → release the free button → click Back to start pose. After ≥4 points "
            "(9~16 spread out recommended), click Fit homography. The image is already undistorted with intrinsics; "
            "the start pose is the gripper-down observation pose, and every recorded point returns here.")

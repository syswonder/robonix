# Description: shared layer of the web calibration station (ported from robot-agilex-robonix, this deployment only).
#
# Coexists with the legacy CLI tool (calibrate_handeye_2d.py): the legacy tool uses the cv2 window mirror (:8079),
# while this is a separate Flask site (default :8080) with button-driven intrinsics/hand-eye/verify steps.

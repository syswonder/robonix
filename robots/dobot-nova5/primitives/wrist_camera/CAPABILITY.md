---
description: Capture a calibrated RGB image while the Nova5 arm is stationary.
---

# Wrist RGB snapshot

Use `robonix/primitive/camera/snapshot` to observe the work surface. The gRPC response contains native-resolution `bgr8` pixels in `nova5_wrist_camera_optical` with three bytes per pixel and the original lens distortion. Pilot receives a JPEG over MCP. The image stamp is zero because the exposure clock is unsynchronized.

A failed calibration or feedback check returns no image. This capability does not move the arm or gripper.

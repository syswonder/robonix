# Piper migration TODOs

The Piper body retains its existing vertical-grasp pipeline. Hand-eye calibration and object detection stay outside this migration pending validation with their users.

- [ ] Hand-eye calibration (assignment row 91). Measure 2D homography error on held-out points across the real work surface and repeat the measurement after recalibration. Evaluate a 3D eye-in-hand transform separately if a deployment needs it. Agree on the supported setup and acceptable error before importing the package or any calibration files.
- [ ] Object detection (assignment row 92). Compare the candidate with the deployed service on the same labeled camera frames. Record false positives, misses, localization error and latency. Include missing targets, stale frames, stream loss and invalid depth. Confirm how callers interpret a valid 2D result, a valid 3D position and unavailable confidence. Agree on the supported camera and scene scope before migration.
